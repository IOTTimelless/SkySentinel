#include <arpa/inet.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>

#include <cstdint>
#include <string>
#include <vector>

#include <gtest/gtest.h>

#include "ros2_gst_video_bridge/video_encoder.hpp"

namespace skysentinel::video {
namespace {

TEST(VideoBridgeTest, CodecProbeFindsLibx264AndRtpMuxer) {
    const auto caps = probe_available_codecs();
    EXPECT_TRUE(caps.has_rtp_muxer);
    EXPECT_TRUE(caps.has_libx264);
    EXPECT_EQ(caps.preferred_codec, "H264_RTP");
}

TEST(VideoBridgeTest, StreamsValidRtpH264PacketsOverLocalhostUdp) {
    // Bind an ephemeral UDP receiver on 127.0.0.1 to verify real RTP packets leave libavformat
    int udp_fd = ::socket(AF_INET, SOCK_DGRAM, 0);
    ASSERT_GE(udp_fd, 0);

    timeval tv{2, 0};
    ::setsockopt(udp_fd, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));

    sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_port = htons(0);
    ASSERT_EQ(::inet_pton(AF_INET, "127.0.0.1", &addr.sin_addr), 1);
    ASSERT_EQ(::bind(udp_fd, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)), 0);

    socklen_t len = sizeof(addr);
    ASSERT_EQ(::getsockname(udp_fd, reinterpret_cast<sockaddr*>(&addr), &len), 0);
    const std::uint16_t port = ntohs(addr.sin_port);
    ASSERT_GT(port, 0);

    StreamerConfig cfg{};
    cfg.target_host = "127.0.0.1";
    cfg.target_port = port;
    cfg.width = 320;
    cfg.height = 240;
    cfg.fps = 15;
    cfg.bitrate_bps = 800000;
    cfg.prefer_h264 = true;

    VideoRtpStreamer streamer;
    std::string err;
    ASSERT_TRUE(streamer.open(cfg, err)) << err;
    EXPECT_EQ(streamer.active_codec(), "H264_RTP");

    // Generate 5 synthetic RGB8 gradient frames
    std::vector<std::uint8_t> rgb(static_cast<std::size_t>(cfg.width * cfg.height * 3), 0);
    for (int f = 0; f < 5; ++f) {
        for (int y = 0; y < cfg.height; ++y) {
            for (int x = 0; x < cfg.width; ++x) {
                const std::size_t idx = static_cast<std::size_t>((y * cfg.width + x) * 3);
                rgb[idx + 0] = static_cast<std::uint8_t>((x + f * 17) & 0xFF);
                rgb[idx + 1] = static_cast<std::uint8_t>((y + f * 9) & 0xFF);
                rgb[idx + 2] = static_cast<std::uint8_t>((x ^ y) & 0xFF);
            }
        }
        ASSERT_TRUE(streamer.push_frame(
            rgb.data(), cfg.width, cfg.height, cfg.width * 3, PixelFormat::RGB8, err))
            << err;
    }
    EXPECT_EQ(streamer.frames_encoded(), 5U);

    // Read at least one UDP RTP packet and verify RFC 3550 header (V=2, PT=96)
    std::uint8_t pkt[2048]{};
    const ssize_t n = ::recv(udp_fd, pkt, sizeof(pkt), 0);
    ASSERT_GT(n, 12);
    const std::uint8_t rtp_version = (pkt[0] >> 6) & 0x03;
    const std::uint8_t payload_type = pkt[1] & 0x7F;
    EXPECT_EQ(rtp_version, 2U);
    EXPECT_EQ(payload_type, 96U);

    streamer.close();
    ::close(udp_fd);
}

TEST(VideoBridgeTest, HandlesResolutionAndPixelFormatChanges) {
    int udp_fd = ::socket(AF_INET, SOCK_DGRAM, 0);
    ASSERT_GE(udp_fd, 0);
    sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_port = htons(0);
    ASSERT_EQ(::inet_pton(AF_INET, "127.0.0.1", &addr.sin_addr), 1);
    ASSERT_EQ(::bind(udp_fd, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)), 0);
    socklen_t len = sizeof(addr);
    ASSERT_EQ(::getsockname(udp_fd, reinterpret_cast<sockaddr*>(&addr), &len), 0);
    const std::uint16_t port = ntohs(addr.sin_port);

    StreamerConfig cfg{};
    cfg.target_host = "127.0.0.1";
    cfg.target_port = port;
    cfg.width = 320;
    cfg.height = 240;

    VideoRtpStreamer streamer;
    std::string err;
    ASSERT_TRUE(streamer.open(cfg, err)) << err;

    std::vector<std::uint8_t> bgr(320 * 240 * 3, 100);
    ASSERT_TRUE(streamer.push_frame(bgr.data(), 320, 240, 320 * 3, PixelFormat::BGR8, err)) << err;

    // Resolution change (e.g., switching between raw and annotated camera image)
    std::vector<std::uint8_t> mono(640 * 480, 180);
    ASSERT_TRUE(streamer.push_frame(mono.data(), 640, 480, 640, PixelFormat::MONO8, err)) << err;
    EXPECT_EQ(streamer.frames_encoded(), 2U);

    streamer.close();
    ::close(udp_fd);
}

}  // namespace
}  // namespace skysentinel::video
