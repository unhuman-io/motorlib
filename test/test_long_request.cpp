// LongRequest: a text api request in several packets.
#include "../long_request.h"
#include <cassert>
#include <string>
#include <vector>

static std::string packet(uint16_t total, uint16_t number, const std::string& part) {
    APIControlPacket header = {};
    header.type = LONG_PACKET;
    header.long_packet.total_length = total;
    header.long_packet.packet_number = number;
    return std::string((char*)&header, sizeof(header)) + part;
}

int main() {
    LongRequest request;
    std::vector<std::string> sent;
    auto receive = [&](std::string p) {
        return std::string(request.receive(p.data(), p.size(), [&](const char* data, uint16_t length) { sent.emplace_back(data, length); }));
    };
    // a short request is itself, and so is nothing
    assert(receive("kp=1") == "kp=1" && receive("") == "" && sent.empty());

    // three packets: the first two are answered with their headers, the last is the request
    const std::string text = "kp=" + std::string(120, '1');
    assert(receive(packet(123, 1, text.substr(0, 56))) == "");
    assert(receive(packet(123, 2, text.substr(56, 56))) == "");
    assert(sent.size() == 2 && sent[1] == packet(123, 2, ""));
    assert(receive(packet(123, 3, text.substr(112) + std::string(5, '\0'))) == text);
    assert(sent.size() == 2);

    // a packet missing, and a request that is too long: answered with text
    assert(receive(packet(123, 1, text.substr(0, 56))) == "");
    assert(receive(packet(123, 3, text.substr(112))) == "" && sent.back() == "long request error");
    assert(receive(packet(MAX_API_DATA_SIZE + 1, 1, text.substr(0, 56))) == "" && sent.size() == 5 && sent.back() == "long request error");

    // a short request in between: the long one is given up, and its next packet is not taken
    sent.clear();
    assert(receive(packet(123, 1, text.substr(0, 56))) == "" && sent.size() == 1);
    assert(receive("kp") == "kp" && receive("") == "");
    assert(receive(packet(123, 2, text.substr(56, 56))) == "" && sent.back() == "long request error");

    // the longest
    const std::string longest(MAX_API_DATA_SIZE, 'x');
    std::string result;
    for (unsigned i = 0, number = 1; i < longest.size(); i += 56, number++) {
        result = receive(packet(MAX_API_DATA_SIZE, number, longest.substr(i, 56)));
    }
    assert(result == longest);
    return 0;
}
