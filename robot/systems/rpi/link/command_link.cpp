#include "systems/rpi/link/command_link.h"

#include <cstdio>

bool CommandLink::open() {
    server_ = net::listenOn(port_);
    if (!server_) {
        std::fprintf(stderr, "[cmd] cannot listen on %u (socket error %d)\n",
                     static_cast<unsigned>(port_), net::lastError());
        return false;
    }
    return true;
}

net::IoResult CommandLink::waitForClient(net::Deadline deadline, const std::atomic<bool>& running) {
    net::Socket client;
    std::string peer;
    const auto accepted = net::acceptClient(server_.get(), client, peer, deadline, running);
    if (accepted == net::IoResult::Ok) {
        client_ = std::move(client);
        peer_ = std::move(peer);
    }
    return accepted;
}

net::IoResult CommandLink::receive(proto::DesiredState& frame, net::Deadline deadline,
                                   const std::atomic<bool>& running,
                                   const std::function<void()>& service) {
    // Keep partial-frame progress across short polls. Restarting recvExact on
    // each poll would discard bytes and desynchronise the command stream.
    auto* bytes = reinterpret_cast<char*>(&frame);
    size_t received = 0;
    while (received < sizeof(frame) && running.load()) {
        if (service) service();
        if (!running.load()) return net::IoResult::Stopped;
        const auto now = net::Clock::now();
        if (now >= deadline) return net::IoResult::Timeout;
        const auto ready = net::waitReady(client_.get(), false,
            std::min(deadline, now + std::chrono::milliseconds(20)), running);
        if (ready == net::IoResult::Timeout) continue;
        if (ready != net::IoResult::Ok) return ready;
        const auto count = ::recv(client_.get(), bytes + received,
                                 static_cast<int>(sizeof(frame) - received), 0);
        if (count == 0) return net::IoResult::Closed;
        if (count < 0) {
            if (net::interrupted(net::lastError()) || net::wouldBlock(net::lastError())) continue;
            return net::IoResult::Error;
        }
        received += static_cast<size_t>(count);
    }
    return running.load() ? net::IoResult::Ok : net::IoResult::Stopped;
}

void CommandLink::acknowledgeStop(const std::atomic<bool>& running) {
    net::sendExact(client_.get(), &proto::END_SESSION_ACK, sizeof(proto::END_SESSION_ACK),
                   net::Clock::now() + std::chrono::milliseconds(100), running);
}

void CommandLink::disconnect() noexcept {
    client_ = net::Socket();
    peer_.clear();
}
