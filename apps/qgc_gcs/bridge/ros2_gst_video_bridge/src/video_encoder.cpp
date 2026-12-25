#include "ros2_gst_video_bridge/video_encoder.hpp"

extern "C" {
#include <libavcodec/avcodec.h>
#include <libavformat/avformat.h>
#include <libavutil/imgutils.h>
#include <libavutil/opt.h>
#include <libswscale/swscale.h>
}

namespace skysentinel::video {

namespace {

AVPixelFormat to_av_pix_fmt(PixelFormat fmt) {
    switch (fmt) {
        case PixelFormat::RGB8: return AV_PIX_FMT_RGB24;
        case PixelFormat::BGR8: return AV_PIX_FMT_BGR24;
        case PixelFormat::MONO8: return AV_PIX_FMT_GRAY8;
    }
    return AV_PIX_FMT_RGB24;
}

}  // namespace

CodecCapabilities probe_available_codecs() {
    CodecCapabilities caps{};
    caps.has_libx264 = (avcodec_find_encoder_by_name("libx264") != nullptr);
    caps.has_mjpeg = (avcodec_find_encoder(AV_CODEC_ID_MJPEG) != nullptr);
    caps.has_rtp_muxer = (av_guess_format("rtp", nullptr, nullptr) != nullptr);
    if (caps.has_rtp_muxer && caps.has_libx264) {
        caps.preferred_codec = "H264_RTP";
    } else if (caps.has_rtp_muxer && caps.has_mjpeg) {
        caps.preferred_codec = "MJPEG_RTP";
    } else {
        caps.preferred_codec = "UNAVAILABLE";
    }
    return caps;
}

VideoRtpStreamer::~VideoRtpStreamer() {
    close();
}

bool VideoRtpStreamer::open(const StreamerConfig& cfg, std::string& error_out) {
    std::lock_guard<std::mutex> lock(mutex_);
    return open_locked(cfg, error_out);
}

void VideoRtpStreamer::close() {
    std::lock_guard<std::mutex> lock(mutex_);
    close_locked();
}

std::string VideoRtpStreamer::active_codec() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return active_codec_;
}

std::string VideoRtpStreamer::stream_uri() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return "udp://" + cfg_.target_host + ":" + std::to_string(cfg_.target_port);
}

bool VideoRtpStreamer::open_locked(const StreamerConfig& cfg, std::string& error_out) {
    close_locked();

    if (cfg.width <= 0 || cfg.height <= 0 || cfg.fps <= 0) {
        error_out = "Invalid video dimensions or fps";
        return false;
    }

    cfg_ = cfg;
    // Ensure even dimensions for YUV420P
    cfg_.width = (cfg.width / 2) * 2;
    cfg_.height = (cfg.height / 2) * 2;

    const AVCodec* codec = nullptr;
    bool using_h264 = false;
    if (cfg_.prefer_h264) {
        codec = avcodec_find_encoder_by_name("libx264");
        using_h264 = (codec != nullptr);
    }
    if (!codec) {
        codec = avcodec_find_encoder(AV_CODEC_ID_MJPEG);
        using_h264 = false;
    }
    if (!codec) {
        error_out = "Neither libx264 nor mjpeg encoder found in libavcodec";
        return false;
    }

    const std::string rtp_url =
        "rtp://" + cfg_.target_host + ":" + std::to_string(cfg_.target_port) + "?pkt_size=1316";

    if (avformat_alloc_output_context2(&fmt_ctx_, nullptr, "rtp", rtp_url.c_str()) < 0 || !fmt_ctx_) {
        error_out = "Failed to allocate RTP AVFormatContext";
        close_locked();
        return false;
    }

    stream_ = avformat_new_stream(fmt_ctx_, codec);
    if (!stream_) {
        error_out = "Failed to create RTP AVStream";
        close_locked();
        return false;
    }

    codec_ctx_ = avcodec_alloc_context3(codec);
    if (!codec_ctx_) {
        error_out = "Failed to allocate AVCodecContext";
        close_locked();
        return false;
    }

    codec_ctx_->width = cfg_.width;
    codec_ctx_->height = cfg_.height;
    codec_ctx_->time_base = AVRational{1, cfg_.fps};
    codec_ctx_->framerate = AVRational{cfg_.fps, 1};
    codec_ctx_->gop_size = cfg_.fps;  // 1-second IDR interval so QGC joins quickly
    codec_ctx_->max_b_frames = 0;
    codec_ctx_->bit_rate = cfg_.bitrate_bps;

    if (using_h264) {
        codec_ctx_->pix_fmt = AV_PIX_FMT_YUV420P;
        av_opt_set(codec_ctx_->priv_data, "preset", "ultrafast", 0);
        av_opt_set(codec_ctx_->priv_data, "tune", "zerolatency", 0);
        av_opt_set(codec_ctx_->priv_data, "profile", "baseline", 0);
        // Repeat SPS/PPS on every IDR so QGC VideoManager decodes mid-stream
        av_opt_set(codec_ctx_->priv_data, "x264-params", "repeat-headers=1:keyint=15", 0);
    } else {
        codec_ctx_->pix_fmt = AV_PIX_FMT_YUVJ420P;
    }

    if (avcodec_open2(codec_ctx_, codec, nullptr) < 0) {
        error_out = "Failed to open video encoder: " + std::string(codec->name);
        close_locked();
        return false;
    }

    if (avcodec_parameters_from_context(stream_->codecpar, codec_ctx_) < 0) {
        error_out = "Failed to copy codec parameters to RTP stream";
        close_locked();
        return false;
    }
    stream_->time_base = codec_ctx_->time_base;

    if (!(fmt_ctx_->oformat->flags & AVFMT_NOFILE)) {
        if (avio_open(&fmt_ctx_->pb, rtp_url.c_str(), AVIO_FLAG_WRITE) < 0) {
            error_out = "Failed to open RTP UDP sink: " + rtp_url;
            close_locked();
            return false;
        }
    }

    AVDictionary* mux_opts = nullptr;
    av_dict_set(&mux_opts, "payload_type", using_h264 ? "96" : "26", 0);
    const int hdr_ret = avformat_write_header(fmt_ctx_, &mux_opts);
    av_dict_free(&mux_opts);
    if (hdr_ret < 0) {
        error_out = "Failed to write RTP header";
        close_locked();
        return false;
    }

    yuv_frame_ = av_frame_alloc();
    pkt_ = av_packet_alloc();
    if (!yuv_frame_ || !pkt_) {
        error_out = "Failed to allocate AVFrame/AVPacket";
        close_locked();
        return false;
    }

    yuv_frame_->format = codec_ctx_->pix_fmt;
    yuv_frame_->width = codec_ctx_->width;
    yuv_frame_->height = codec_ctx_->height;
    if (av_frame_get_buffer(yuv_frame_, 32) < 0) {
        error_out = "Failed to allocate YUV frame buffer";
        close_locked();
        return false;
    }

    active_codec_ = using_h264 ? "H264_RTP" : "MJPEG_RTP";
    next_pts_ = 0;
    open_ = true;
    return true;
}

void VideoRtpStreamer::close_locked() {
    if (open_ && fmt_ctx_) {
        av_write_trailer(fmt_ctx_);
    }
    if (sws_ctx_) {
        sws_freeContext(sws_ctx_);
        sws_ctx_ = nullptr;
    }
    if (pkt_) {
        av_packet_free(&pkt_);
    }
    if (yuv_frame_) {
        av_frame_free(&yuv_frame_);
    }
    if (codec_ctx_) {
        avcodec_free_context(&codec_ctx_);
    }
    if (fmt_ctx_) {
        if (!(fmt_ctx_->oformat->flags & AVFMT_NOFILE) && fmt_ctx_->pb) {
            avio_closep(&fmt_ctx_->pb);
        }
        avformat_free_context(fmt_ctx_);
        fmt_ctx_ = nullptr;
    }
    stream_ = nullptr;
    open_ = false;
}

bool VideoRtpStreamer::push_frame(
    const std::uint8_t* data,
    int width,
    int height,
    int step_bytes,
    PixelFormat fmt,
    std::string& error_out) {
    if (!data || width <= 0 || height <= 0 || step_bytes <= 0) {
        error_out = "Invalid input frame buffer";
        return false;
    }

    std::lock_guard<std::mutex> lock(mutex_);
    const int even_w = (width / 2) * 2;
    const int even_h = (height / 2) * 2;

    if (!open_ || cfg_.width != even_w || cfg_.height != even_h) {
        StreamerConfig next_cfg = cfg_;
        next_cfg.width = even_w;
        next_cfg.height = even_h;
        if (!open_locked(next_cfg, error_out)) {
            return false;
        }
    }

    if (!sws_ctx_ || last_src_fmt_ != fmt) {
        if (sws_ctx_) {
            sws_freeContext(sws_ctx_);
        }
        sws_ctx_ = sws_getContext(
            width,
            height,
            to_av_pix_fmt(fmt),
            codec_ctx_->width,
            codec_ctx_->height,
            codec_ctx_->pix_fmt,
            SWS_FAST_BILINEAR,
            nullptr,
            nullptr,
            nullptr);
        if (!sws_ctx_) {
            error_out = "Failed to initialize libswscale context";
            return false;
        }
        last_src_fmt_ = fmt;
    }

    if (av_frame_make_writable(yuv_frame_) < 0) {
        error_out = "AVFrame is not writable";
        return false;
    }

    const std::uint8_t* src_slices[1] = {data};
    int src_stride[1] = {step_bytes};
    sws_scale(
        sws_ctx_,
        src_slices,
        src_stride,
        0,
        height,
        yuv_frame_->data,
        yuv_frame_->linesize);

    yuv_frame_->pts = next_pts_++;

    int ret = avcodec_send_frame(codec_ctx_, yuv_frame_);
    if (ret < 0) {
        error_out = "avcodec_send_frame failed";
        return false;
    }

    while (ret >= 0) {
        ret = avcodec_receive_packet(codec_ctx_, pkt_);
        if (ret == AVERROR(EAGAIN) || ret == AVERROR_EOF) {
            break;
        }
        if (ret < 0) {
            error_out = "avcodec_receive_packet failed";
            return false;
        }

        av_packet_rescale_ts(pkt_, codec_ctx_->time_base, stream_->time_base);
        pkt_->stream_index = stream_->index;
        const int write_ret = av_interleaved_write_frame(fmt_ctx_, pkt_);
        av_packet_unref(pkt_);
        if (write_ret < 0) {
            error_out = "av_interleaved_write_frame (RTP) failed";
            return false;
        }
    }

    ++frames_encoded_;
    return true;
}

}  // namespace skysentinel::video
