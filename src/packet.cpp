#include "city_tsp/packet.hpp"

#include <cstddef>
#include <limits>
#include <stdexcept>
#include <utility>

namespace city_tsp {
namespace {

constexpr std::string_view kMagic = "CTS1";
constexpr std::uint64_t kMaxChildren = 1'000'000;
constexpr std::uint64_t kMaxLabel = 1'000'000;
constexpr int kMaxDepth = 256;

void append_varint(std::string& out, std::uint64_t value) {
    while (value >= 0x80U) {
        out.push_back(static_cast<char>((value & 0x7FU) | 0x80U));
        value >>= 7U;
    }
    out.push_back(static_cast<char>(value));
}

class Reader {
public:
    explicit Reader(std::string_view bytes) : bytes_(bytes) {}

    [[nodiscard]] bool empty() const noexcept { return pos_ == bytes_.size(); }
    [[nodiscard]] std::size_t remaining() const noexcept { return bytes_.size() - pos_; }

    std::uint8_t u8() {
        if (empty()) {
            throw std::runtime_error("packet: unexpected end of input");
        }
        return static_cast<std::uint8_t>(bytes_[pos_++]);
    }

    std::uint64_t varint() {
        std::uint64_t value = 0;
        unsigned shift = 0;
        for (;;) {
            const std::uint8_t byte = u8();
            value |= static_cast<std::uint64_t>(byte & 0x7FU) << shift;
            if ((byte & 0x80U) == 0U) {
                return value;
            }
            shift += 7U;
            if (shift >= 64U) {
                throw std::runtime_error("packet: varint overflow");
            }
        }
    }

    std::string_view bytes(std::size_t count) {
        if (count > remaining()) {
            throw std::runtime_error("packet: truncated byte string");
        }
        const std::string_view result = bytes_.substr(pos_, count);
        pos_ += count;
        return result;
    }

private:
    std::string_view bytes_;
    std::size_t pos_ = 0;
};

void encode_node(std::string& out, const RouteNode& node) {
    if (node.kind == RouteNode::Kind::City) {
        out.push_back('C');
        append_varint(out, node.city);
        return;
    }

    out.push_back('M');
    append_varint(out, node.label.size());
    out.append(node.label);
    append_varint(out, node.children.size());
    for (const RouteNode& child : node.children) {
        encode_node(out, child);
    }
}

RouteNode decode_node(Reader& reader, int depth) {
    if (depth > kMaxDepth) {
        throw std::runtime_error("packet: nesting is too deep");
    }

    const std::uint8_t tag = reader.u8();
    if (tag == 'C') {
        const std::uint64_t id = reader.varint();
        if (id > std::numeric_limits<std::uint32_t>::max()) {
            throw std::runtime_error("packet: city id overflow");
        }
        return RouteNode::make_city(static_cast<std::uint32_t>(id));
    }
    if (tag != 'M') {
        throw std::runtime_error("packet: unknown node tag");
    }

    const std::uint64_t label_size = reader.varint();
    if (label_size > kMaxLabel) {
        throw std::runtime_error("packet: meta label is too large");
    }
    const std::string_view label_view = reader.bytes(static_cast<std::size_t>(label_size));
    const std::uint64_t child_count = reader.varint();
    if (child_count > kMaxChildren) {
        throw std::runtime_error("packet: too many children");
    }

    std::vector<RouteNode> children;
    children.reserve(static_cast<std::size_t>(child_count));
    for (std::uint64_t i = 0; i < child_count; ++i) {
        children.push_back(decode_node(reader, depth + 1));
    }
    return RouteNode::make_meta(std::string(label_view), std::move(children));
}

void expand_node_into(const RouteNode& node, std::vector<std::uint32_t>& out) {
    if (node.kind == RouteNode::Kind::City) {
        out.push_back(node.city);
        return;
    }
    for (const RouteNode& child : node.children) {
        expand_node_into(child, out);
    }
}

} // namespace

RouteNode RouteNode::make_city(std::uint32_t id) {
    RouteNode node;
    node.kind = Kind::City;
    node.city = id;
    return node;
}

RouteNode RouteNode::make_meta(std::string label, std::vector<RouteNode> children) {
    RouteNode node;
    node.kind = Kind::Meta;
    node.label = std::move(label);
    node.children = std::move(children);
    return node;
}

std::string encode_packet(const RoutePacket& packet) {
    std::string out;
    out.reserve(64);
    out.append(kMagic);
    out.push_back(packet.closed ? '1' : '0');
    append_varint(out, packet.cost);
    append_varint(out, packet.nodes.size());
    for (const RouteNode& node : packet.nodes) {
        encode_node(out, node);
    }
    return out;
}

RoutePacket decode_packet(std::string_view bytes) {
    Reader reader(bytes);
    const std::string_view magic = reader.bytes(kMagic.size());
    if (magic != kMagic) {
        throw std::runtime_error("packet: bad magic");
    }

    RoutePacket packet;
    packet.closed = reader.u8() != 0;
    packet.cost = reader.varint();
    const std::uint64_t count = reader.varint();
    if (count > kMaxChildren) {
        throw std::runtime_error("packet: too many top-level nodes");
    }
    packet.nodes.reserve(static_cast<std::size_t>(count));
    for (std::uint64_t i = 0; i < count; ++i) {
        packet.nodes.push_back(decode_node(reader, 0));
    }
    if (!reader.empty()) {
        throw std::runtime_error("packet: trailing bytes");
    }
    return packet;
}

std::string encode_packet_stream(const std::vector<RoutePacket>& packets) {
    std::string out;
    append_varint(out, packets.size());
    for (const RoutePacket& packet : packets) {
        const std::string encoded = encode_packet(packet);
        append_varint(out, encoded.size());
        out.append(encoded);
    }
    return out;
}

std::vector<RoutePacket> decode_packet_stream(std::string_view bytes) {
    Reader reader(bytes);
    const std::uint64_t count = reader.varint();
    if (count > kMaxChildren) {
        throw std::runtime_error("packet stream: too many packets");
    }

    std::vector<RoutePacket> packets;
    packets.reserve(static_cast<std::size_t>(count));
    for (std::uint64_t i = 0; i < count; ++i) {
        const std::uint64_t size = reader.varint();
        packets.push_back(decode_packet(reader.bytes(static_cast<std::size_t>(size))));
    }
    if (!reader.empty()) {
        throw std::runtime_error("packet stream: trailing bytes");
    }
    return packets;
}

std::vector<std::uint32_t> expand_route(const RoutePacket& packet) {
    std::vector<std::uint32_t> out;
    for (const RouteNode& node : packet.nodes) {
        expand_node_into(node, out);
    }
    return out;
}

std::vector<std::uint32_t> expand_node(const RouteNode& node) {
    std::vector<std::uint32_t> out;
    expand_node_into(node, out);
    return out;
}

} // namespace city_tsp

// Full audit target
