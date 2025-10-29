#include "UDPSocket.h"
#include <unistd.h>
#include <cstring>
#include <cerrno>
#include <iostream>

UDPSocket::UDPSocket() : sock_fd_(-1), is_bound_(false) {
    sock_fd_ = socket(AF_INET, SOCK_DGRAM, 0);
    if (sock_fd_ < 0) {
        std::cerr << "[UDPSocket] Failed to create socket" << std::endl;
    }
}

UDPSocket::~UDPSocket() {
    if (sock_fd_ >= 0) {
        close(sock_fd_);
    }
}

bool UDPSocket::send(const std::string& data, const std::string& address, int port) {
    struct sockaddr_in dest_addr;
    memset(&dest_addr, 0, sizeof(dest_addr));
    dest_addr.sin_family = AF_INET;
    dest_addr.sin_port = htons(port);

    if (inet_pton(AF_INET, address.c_str(), &dest_addr.sin_addr) <= 0) {
        std::cerr << "[UDPSocket] Invalid address: " << address << std::endl;
        return false;
    }

    ssize_t sent = sendto(sock_fd_, data.c_str(), data.size(), 0,
                          (struct sockaddr*)&dest_addr, sizeof(dest_addr));

    return sent == (ssize_t)data.size();
}

bool UDPSocket::bind(int port) {
    memset(&recv_addr_, 0, sizeof(recv_addr_));
    recv_addr_.sin_family = AF_INET;
    recv_addr_.sin_addr.s_addr = INADDR_ANY;
    recv_addr_.sin_port = htons(port);

    // Allow multiple sockets to use the same port (for SSL-Vision multicast)
    int reuse = 1;
    setsockopt(sock_fd_, SOL_SOCKET, SO_REUSEADDR, &reuse, sizeof(reuse));
#ifdef SO_REUSEPORT
    setsockopt(sock_fd_, SOL_SOCKET, SO_REUSEPORT, &reuse, sizeof(reuse));
#endif

    if (::bind(sock_fd_, (struct sockaddr*)&recv_addr_, sizeof(recv_addr_)) < 0) {
        std::cerr << "[UDPSocket] Failed to bind to port " << port << std::endl;
        return false;
    }

    // Join multicast group for SSL-Vision
    struct ip_mreq mreq;
    memset(&mreq, 0, sizeof(mreq));
    mreq.imr_multiaddr.s_addr = inet_addr("224.5.23.2");
    mreq.imr_interface.s_addr = htonl(INADDR_ANY);

    if (setsockopt(sock_fd_, IPPROTO_IP, IP_ADD_MEMBERSHIP, &mreq, sizeof(mreq)) < 0) {
        mreq.imr_interface.s_addr = inet_addr("127.0.0.1");
        if (setsockopt(sock_fd_, IPPROTO_IP, IP_ADD_MEMBERSHIP, &mreq, sizeof(mreq)) < 0) {
            std::cerr << "[UDPSocket] Warning: Failed to join multicast group" << std::endl;
        }
    }

    std::cout << "[UDPSocket] Bound to port " << port << " for vision data" << std::endl;

    is_bound_ = true;
    return true;
}

bool UDPSocket::receive(std::string& data, int timeout_ms) {
    if (!is_bound_) {
        std::cerr << "[UDPSocket] Socket not bound, call bind() first" << std::endl;
        return false;
    }

    // Set timeout
    struct timeval tv;
    tv.tv_sec = timeout_ms / 1000;
    tv.tv_usec = (timeout_ms % 1000) * 1000;
    setsockopt(sock_fd_, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));

    char buffer[65536];
    struct sockaddr_in sender_addr;
    socklen_t sender_len = sizeof(sender_addr);

    ssize_t received = recvfrom(sock_fd_, buffer, sizeof(buffer), 0,
                                (struct sockaddr*)&sender_addr, &sender_len);

    if (received > 0) {
        data.assign(buffer, received);
        return true;
    }

    if (received < 0 && errno != EWOULDBLOCK && errno != EAGAIN) {
        std::perror("[UDPSocket] recvfrom");
    }

    return false;
}
