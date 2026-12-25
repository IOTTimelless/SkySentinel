#pragma once

#include <cstdint>
#include <mutex>
#include <string>

#include "skysentinel_ipc/protocol.hpp"

struct AVCodecContext;
struct AVFormatContext;
struct AVFrame;
struct AVPacket;
struct AVStream;
struct SwsContext;

namespace skysentinel::video {

enum class PixelFormat : std::uint8_t {
    RGB8 = 0,
    BGR8 = 1,
    MONO8 = 2,
};

struct CodecCapabilities {
    bool has_libx264 = false;
    bool has_mjpeg = false;
    bool has_rtp_muxer = false;
    std::string preferred_codec;  // "H264_RTP" | "MJPEG_RTP" | "UNAVAILABLE"
};

struct StreamerConfig {
    std::string target_host = std::string(ipc::v1::kDefaultVideoHost);
    std::uint16_t target_port = ipc::v1::kDefaultVideoRtpPort;
    int width = 640;
    int height = 480;
    int fps = 15;
    int bitrate_bps = 1500000;
    bool prefer_h264 = true;
};

// Probes libavcodec/libavformat encoders available in the current runtime environment.
CodecCapabilities probe_available_codecs();

// Real-time H.264 (libx264) / MJPEG RTP UDP video streamer using FFmpeg libav* APIs.
// Streams RFC 6184 H.264 over UDP RTP (payload type 96) directly to 127.0.0.1:5600
// for QGC's native VideoManager.
class VideoRtpStreamer {
public:
    VideoRtpStreamer() = default;
    ~VideoRtpStreamer();

    VideoRtpStreamer(const VideoRtpStreamer&) = delete;
    VideoRtpStreamer& operator=(const VideoRtpStreamer&) = delete;

    bool open(const StreamerConfig& cfg, std::string& error_out);
    void close();

    bool is_open() const noexcept { return open_; }
    std::string active_codec() const;
    std::string stream_uri() const;
    std::uint64_t frames_encoded() const noexcept { return frames_encoded_; }

    // Encodes one raw image frame and sends resulting RTP packet(s) over UDP.
    // Automatically re-opens the encoder if frame dimensions change.
    bool push_frame(
        const std::uint8_t* data,
        int width,
        int height,
        int step_bytes,
        PixelFormat fmt,
        std::string& error_out);

private:
    bool open_locked(const StreamerConfig& cfg, std::string& error_out);
    void close_locked();

    mutable std::mutex mutex_;
    bool open_ = false;
    StreamerConfig cfg_{};
    std::string active_codec_ = "UNAVAILABLE";
    std::uint64_t frames_encoded_ = 0;
    std::int64_t next_pts_ = 0;

    AVFormatContext* fmt_ctx_ = nullptr;
    AVCodecContext* codec_ctx_ = nullptr;
    AVStream* stream_ = nullptr;
    AVFrame* yuv_frame_ = nullptr;
    AVPacket* pkt_ = nullptr;
    SwsContext* sws_ctx_ = nullptr;
    PixelFormat last_src_fmt_ = PixelFormat::RGB8;
};

}  // namespace skysentinel::video
