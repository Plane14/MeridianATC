#pragma once

#include "json.hpp"
#ifdef _WIN32
#include <winsock2.h>
#include <ws2tcpip.h>
#else
#include <arpa/inet.h>
#include <fcntl.h>
#include <sys/socket.h>
#include <unistd.h>
#endif
#include <algorithm>
#include <cstdint>
#include <random>
#include <string>
#include <vector>

namespace Meridian {
class Udp {
#ifdef _WIN32
    SOCKET fd = INVALID_SOCKET;
    bool started = false;
#else
    int fd = -1;
#endif
    uint64_t nextChunkId = static_cast<uint64_t>(std::random_device{}()) << 16 | 1;
public:
    static constexpr size_t ChunkThreshold = 8192;
    static constexpr size_t ChunkSliceSize = 7500;
    static constexpr size_t MaxChunks = 64;

    ~Udp() { Close(); }
    bool Open(int port) {
        Close();
#ifdef _WIN32
        WSADATA data;
        if (WSAStartup(MAKEWORD(2, 2), &data)) return false;
        started = true;
#endif
        fd = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
#ifdef _WIN32
        if (fd == INVALID_SOCKET) { Close(); return false; }
        u_long nonblocking = 1;
        if (ioctlsocket(fd, FIONBIO, &nonblocking)) { Close(); return false; }
        BOOL exclusive = TRUE;
        setsockopt(fd, SOL_SOCKET, SO_EXCLUSIVEADDRUSE, reinterpret_cast<const char*>(&exclusive), sizeof(exclusive));
#else
        if (fd < 0) return false;
        const int flags = fcntl(fd, F_GETFL, 0);
        if (flags < 0 || fcntl(fd, F_SETFL, flags | O_NONBLOCK) < 0) { Close(); return false; }
#endif
        sockaddr_in address{};
        address.sin_family = AF_INET;
        address.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
        address.sin_port = htons(static_cast<unsigned short>(port));
        if (bind(fd, reinterpret_cast<sockaddr*>(&address), sizeof(address))) { Close(); return false; }
        return true;
    }
    bool Receive(std::string& text, sockaddr_in& from) {
        char buffer[65536];
#ifdef _WIN32
        int size = sizeof(from);
#else
        socklen_t size = sizeof(from);
#endif
        auto n = recvfrom(fd, buffer, sizeof(buffer), 0, reinterpret_cast<sockaddr*>(&from), &size);
        if (n <= 0 || from.sin_addr.s_addr != htonl(INADDR_LOOPBACK)) return false;
        text.assign(buffer, static_cast<size_t>(n));
        return true;
    }
    void Send(const std::string& text, const sockaddr_in& to) {
        sendto(fd, text.data(), static_cast<int>(text.size()), 0,
               reinterpret_cast<const sockaddr*>(&to), sizeof(to));
    }
    void SendChunked(const std::string& text, const sockaddr_in& to) {
        if (text.size() <= ChunkThreshold) {
            Send(text, to);
            return;
        }
        // Slice on UTF-8 codepoint boundaries so multi-byte characters are
        // never bisected across chunks (which would make json::dump throw).
        std::vector<std::string> slices;
        size_t offset = 0;
        while (offset < text.size()) {
            size_t end = std::min(offset + ChunkSliceSize, text.size());
            if (end < text.size()) {
                size_t back = end;
                while (back > offset && (static_cast<unsigned char>(text[back]) & 0xC0) == 0x80)
                    --back;
                if (back > offset) end = back;
            }
            if (end == offset) end = std::min(offset + ChunkSliceSize, text.size());
            slices.push_back(text.substr(offset, end - offset));
            offset = end;
        }
        if (slices.size() > MaxChunks) return;
        const uint64_t id = nextChunkId++;
        const size_t total = slices.size();
        for (size_t i = 0; i < total; ++i) {
            nlohmann::json chunk = {
                {"v", 2},
                {"t", "chunk"},
                {"id", id},
                {"i", i},
                {"n", total},
                {"d", slices[i]}
            };
            Send(chunk.dump(), to);
        }
    }
    void Close() {
#ifdef _WIN32
        if (fd != INVALID_SOCKET) closesocket(fd);
        fd = INVALID_SOCKET;
        if (started) WSACleanup();
        started = false;
#else
        if (fd >= 0) close(fd);
        fd = -1;
#endif
    }
};
}
