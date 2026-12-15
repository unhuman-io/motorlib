#pragma once

#include <algorithm>
#include <cstdint>
#include <cstring>
#include "motor_messages/motor_messages.h"

// A text api request that comes in several packets: each is a LONG_PACKET header
// (APIControlPacket) and a part of the request. Every packet but the last is answered
// with its header, or with text if the request is not taken.
class LongRequest {
 public:
    // packet: what was received, length bytes of it. Returns what there is to parse:
    // packet itself if it is not of a long request, the whole request with its last
    // packet, and an empty string before that. send(data, length) sends an answer.
    template <class Send>
    char* receive(char* packet, int length, Send send) {
        APIControlPacket header = {};
        const int header_size = sizeof(header);
        if (length >= header_size && packet[0] == 0) {
            std::memcpy(&header, packet, header_size);
        }
        if (length < header_size || packet[0] != 0 || header.type != LONG_PACKET) {
            if (length > 0) {
                // another request: a long one that was not finished is given up
                total_ = 0;
                number_ = 0;
            }
            return packet;
        }
        const uint16_t total = header.long_packet.total_length;
        const uint16_t number = header.long_packet.packet_number;
        if (number == 1) {
            total_ = total;
            received_ = 0;
            number_ = 0;
        }
        const int count = std::min<int>(length - header_size, total_ - received_);
        if (total > MAX_API_DATA_SIZE || total != total_ || number != number_ + 1 || count <= 0) {
            total_ = 0;
            received_ = 0;
            number_ = 0;
            static const char error[] = "long request error";
            send(error, sizeof(error) - 1);
            return empty_;
        }
        std::memcpy(request_ + received_, packet + header_size, count);
        received_ += count;
        number_ = number;
        if (received_ < total_) {
            send(packet, header_size);
            return empty_;
        }
        request_[total_] = 0;
        total_ = 0;
        received_ = 0;
        number_ = 0;
        return request_;
    }

 private:
    char request_[MAX_API_DATA_SIZE + 1];
    char empty_[1] = {};
    uint16_t total_ = 0, received_ = 0, number_ = 0;
};
