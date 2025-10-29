#pragma once

#include <string>
#include <sys/socket.h>
#include <netinet/in.h>
#include <arpa/inet.h>

class UDPSocket {
public:
    UDPSocket();
    ~UDPSocket();

    // Send data to specified address and port
    bool send(const std::string& data, const std::string& address, int port);

    // Receive data (blocking with timeout)
    bool receive(std::string& data, int timeout_ms = 100);

    // Bind to port for receiving
    bool bind(int port);

private:
    int sock_fd_;
    struct sockaddr_in recv_addr_;
    bool is_bound_;
};
