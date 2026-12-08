// udp.h - pembungkus UDP non-blocking (Windows Winsock / Linux POSIX)
#pragma once
#include <cstdint>
#include <cstdio>
#include <cstring>

#ifdef _WIN32
  #ifndef WIN32_LEAN_AND_MEAN
  #define WIN32_LEAN_AND_MEAN
  #endif
  #include <winsock2.h>
  #include <ws2tcpip.h>
  #include <mstcpip.h>
  #ifndef SIO_UDP_CONNRESET
  #define SIO_UDP_CONNRESET _WSAIOW(IOC_VENDOR, 12)
  #endif
  #ifdef _MSC_VER
  #pragma comment(lib, "ws2_32.lib")
  #endif
  typedef SOCKET sock_t;
  static const sock_t kBadSock = INVALID_SOCKET;
#else
  #include <arpa/inet.h>
  #include <fcntl.h>
  #include <netinet/in.h>
  #include <sys/socket.h>
  #include <unistd.h>
  typedef int sock_t;
  static const sock_t kBadSock = -1;
#endif

class UdpSocket {
public:
    ~UdpSocket() { close(); }

    // Buka socket UDP dan bind ke semua antarmuka pada localPort (non-blocking).
    bool open(uint16_t localPort)
    {
#ifdef _WIN32
        WSADATA wsa;
        if (WSAStartup(MAKEWORD(2, 2), &wsa) != 0) { return false; }
        wsaStarted_ = true;
#endif
        s_ = ::socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
        if (s_ == kBadSock) { return false; }

        sockaddr_in a;
        std::memset(&a, 0, sizeof a);
        a.sin_family      = AF_INET;
        a.sin_addr.s_addr = htonl(INADDR_ANY);
        a.sin_port        = htons(localPort);
        if (::bind(s_, (sockaddr *)&a, sizeof a) != 0) { close(); return false; }

#ifdef _WIN32
        u_long nb = 1;
        ioctlsocket(s_, FIONBIO, &nb);
        // Matikan error WSAECONNRESET (ICMP "port unreachable") pada UDP
        BOOL newBehavior = FALSE;
        DWORD bytes = 0;
        WSAIoctl(s_, SIO_UDP_CONNRESET, &newBehavior, sizeof newBehavior, nullptr, 0, &bytes, nullptr, nullptr);
#else
        fcntl(s_, F_SETFL, fcntl(s_, F_GETFL, 0) | O_NONBLOCK);
#endif
        return true;
    }

    bool sendTo(const char *ip, uint16_t port, const void *data, int len)
    {
        sockaddr_in a;
        std::memset(&a, 0, sizeof a);
        a.sin_family = AF_INET;
        a.sin_port   = htons(port);
        if (inet_pton(AF_INET, ip, &a.sin_addr) != 1) { return false; }
        return ::sendto(s_, (const char *)data, len, 0, (sockaddr *)&a, sizeof a) == len;
    }

    // Return jumlah byte, atau -1 jika tidak ada data.
    int recv(void *buf, int cap)
    {
        int n = (int)::recvfrom(s_, (char *)buf, cap, 0, nullptr, nullptr);
        return n > 0 ? n : -1;
    }

    void close()
    {
        if (s_ != kBadSock) {
#ifdef _WIN32
            closesocket(s_);
#else
            ::close(s_);
#endif
            s_ = kBadSock;
        }
#ifdef _WIN32
        if (wsaStarted_) { WSACleanup(); wsaStarted_ = false; }
#endif
    }

private:
    sock_t s_ = kBadSock;
#ifdef _WIN32
    bool wsaStarted_ = false;
#endif
};
