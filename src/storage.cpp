#include "city_tsp/storage.hpp"

#include <algorithm>
#include <array>
#include <bit>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <fstream>
#include <sstream>
#include <stdexcept>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace city_tsp {
namespace {

constexpr std::string_view kMagic = "SMAP";
constexpr std::uint32_t kVersion = 1;
constexpr std::size_t kHeaderSize = 4U + 4U + 4U + 8U + 4U + 4U + 4U + 8U;

class Writer {
public:
    void u8(std::uint8_t value) { data_.push_back(static_cast<char>(value)); }
    void u32(std::uint32_t value) {
        for (int i = 0; i < 4; ++i) {
            data_.push_back(static_cast<char>((value >> (8U * i)) & 0xFFU));
        }
    }
    void i32(std::int32_t value) { u32(static_cast<std::uint32_t>(value)); }
    void u64(std::uint64_t value) {
        for (int i = 0; i < 8; ++i) {
            data_.push_back(static_cast<char>((value >> (8U * i)) & 0xFFU));
        }
    }
    void str(std::string_view value) {
        u32(static_cast<std::uint32_t>(value.size()));
        data_.append(value);
    }
    void raw(std::string_view value) { data_.append(value); }
    [[nodiscard]] std::string take() { return std::move(data_); }

private:
    std::string data_;
};

class Reader {
public:
    explicit Reader(std::string_view data) : data_(data) {}

    [[nodiscard]] std::size_t remaining() const noexcept {
        return data_.size() - position_;
    }
    [[nodiscard]] std::string_view rest() const { return data_.substr(position_); }

    void need(std::size_t bytes) const {
        if (remaining() < bytes) {
            throw std::runtime_error("smap: truncated payload");
        }
    }
    [[nodiscard]] std::uint8_t u8() {
        need(1);
        return static_cast<std::uint8_t>(data_[position_++]);
    }
    [[nodiscard]] std::uint32_t u32() {
        need(4);
        std::uint32_t value = 0;
        for (int i = 0; i < 4; ++i) {
            value |= static_cast<std::uint32_t>(
                         static_cast<std::uint8_t>(data_[position_ + static_cast<std::size_t>(i)]))
                     << (8U * static_cast<unsigned>(i));
        }
        position_ += 4;
        return value;
    }
    [[nodiscard]] std::int32_t i32() { return static_cast<std::int32_t>(u32()); }
    [[nodiscard]] std::uint64_t u64() {
        need(8);
        std::uint64_t value = 0;
        for (int i = 0; i < 8; ++i) {
            value |= static_cast<std::uint64_t>(
                         static_cast<std::uint8_t>(data_[position_ + static_cast<std::size_t>(i)]))
                     << (8U * static_cast<unsigned>(i));
        }
        position_ += 8;
        return value;
    }
    [[nodiscard]] std::string_view bytes(std::size_t count) {
        need(count);
        const std::string_view result = data_.substr(position_, count);
        position_ += count;
        return result;
    }
    [[nodiscard]] std::string str() {
        const std::uint32_t count = u32();
        return std::string(bytes(count));
    }
    /// Bulk decode of `count` little-endian u64 values. On little-endian hosts
    /// this collapses to one memcpy, which matters for the ~60 MiB gate tables.
    void u64_block(std::uint64_t* destination, std::size_t count) {
        need(count * sizeof(std::uint64_t));
        if constexpr (std::endian::native == std::endian::little) {
            std::memcpy(destination, data_.data() + position_,
                        count * sizeof(std::uint64_t));
            position_ += count * sizeof(std::uint64_t);
        } else {
            for (std::size_t i = 0; i < count; ++i) {
                destination[i] = u64();
            }
        }
    }
    void expect_end() const {
        if (remaining() != 0U) {
            throw std::runtime_error("smap: trailing bytes in payload");
        }
    }

private:
    std::string_view data_;
    std::size_t position_ = 0;
};

using CrcTables = std::array<std::array<std::uint64_t, 256>, 8>;

/// Slice-by-8 tables for CRC-64/XZ (reflected polynomial
/// 0xC96C5795D7870F42). The wider inner step keeps checksumming the large
/// binary payload I/O-bound instead of CPU-bound.
[[nodiscard]] constexpr CrcTables make_crc64_tables() {
    CrcTables tables{};
    for (std::size_t i = 0; i < 256; ++i) {
        std::uint64_t value = i;
        for (int bit = 0; bit < 8; ++bit) {
            value = (value & 1U) != 0U ? (value >> 1U) ^ 0xC96C5795D7870F42ULL
                                       : value >> 1U;
        }
        tables[0][i] = value;
    }
    for (std::size_t slice = 1; slice < tables.size(); ++slice) {
        for (std::size_t i = 0; i < 256; ++i) {
            const std::uint64_t previous = tables[slice - 1U][i];
            tables[slice][i] =
                (previous >> 8U) ^ tables[0][previous & 0xFFU];
        }
    }
    return tables;
}

inline constexpr CrcTables kCrc64Tables = make_crc64_tables();

[[nodiscard]] std::uint64_t crc64(std::string_view bytes) noexcept {
    std::uint64_t crc = 0xFFFFFFFFFFFFFFFFULL;
    const char* cursor = bytes.data();
    std::size_t remaining = bytes.size();
    if constexpr (std::endian::native == std::endian::little) {
        while (remaining >= 8U) {
            std::uint64_t word = 0;
            std::memcpy(&word, cursor, sizeof(word));
            crc ^= word;
            crc = kCrc64Tables[7][crc & 0xFFU] ^
                  kCrc64Tables[6][(crc >> 8U) & 0xFFU] ^
                  kCrc64Tables[5][(crc >> 16U) & 0xFFU] ^
                  kCrc64Tables[4][(crc >> 24U) & 0xFFU] ^
                  kCrc64Tables[3][(crc >> 32U) & 0xFFU] ^
                  kCrc64Tables[2][(crc >> 40U) & 0xFFU] ^
                  kCrc64Tables[1][(crc >> 48U) & 0xFFU] ^
                  kCrc64Tables[0][(crc >> 56U) & 0xFFU];
            cursor += 8;
            remaining -= 8;
        }
    }
    for (std::size_t i = 0; i < remaining; ++i) {
        const auto index = static_cast<std::uint8_t>(
            (crc ^ static_cast<std::uint8_t>(cursor[i])) & 0xFFU);
        crc = kCrc64Tables[0][index] ^ (crc >> 8U);
    }
    return ~crc;
}

[[nodiscard]] std::string read_file(const std::string& path) {
    std::ifstream stream(path, std::ios::binary);
    if (!stream) {
        throw std::runtime_error("smap: cannot open '" + path + "'");
    }
    stream.seekg(0, std::ios::end);
    const std::streamoff size = stream.tellg();
    if (size < 0) {
        throw std::runtime_error("smap: cannot determine file size");
    }
    stream.seekg(0, std::ios::beg);
    std::string data(static_cast<std::size_t>(size), '\0');
    if (size > 0) {
        stream.read(data.data(), size);
        if (!stream) {
            throw std::runtime_error("smap: cannot read '" + path + "'");
        }
    }
    return data;
}

void write_file(const std::string& path, std::string_view data) {
    std::ofstream stream(path, std::ios::binary | std::ios::trunc);
    if (!stream) {
        throw std::runtime_error("smap: cannot create '" + path + "'");
    }
    stream.write(data.data(), static_cast<std::streamsize>(data.size()));
    if (!stream) {
        throw std::runtime_error("smap: cannot write '" + path + "'");
    }
}

struct Header {
    std::uint32_t version = 0;
    std::uint32_t node_count = 0;
    std::uint64_t edge_count = 0;
    std::uint32_t system_count = 0;
    std::uint32_t gate_count = 0;
    std::uint32_t max_cluster_size = 0;
    std::uint64_t checksum = 0;
};

[[nodiscard]] Header parse_header(std::string_view file) {
    if (file.size() < kHeaderSize) {
        throw std::runtime_error("smap: file is shorter than the header");
    }
    Reader reader(file.substr(0, kHeaderSize));
    if (reader.bytes(kMagic.size()) != kMagic) {
        throw std::runtime_error("smap: invalid magic");
    }
    Header header;
    header.version = reader.u32();
    header.node_count = reader.u32();
    header.edge_count = reader.u64();
    header.system_count = reader.u32();
    header.gate_count = reader.u32();
    header.max_cluster_size = reader.u32();
    header.checksum = reader.u64();
    if (header.version != kVersion) {
        throw std::runtime_error("smap: unsupported version");
    }
    if (header.node_count == 0U) {
        throw std::runtime_error("smap: node count is zero");
    }
    if (header.node_count > 50'000'000U) {
        throw std::runtime_error("smap: node count is unreasonably large");
    }
    if (header.system_count == 0U || header.system_count > header.node_count) {
        throw std::runtime_error("smap: invalid system count");
    }
    if (header.gate_count > header.node_count) {
        throw std::runtime_error("smap: invalid gate count");
    }
    if (header.max_cluster_size == 0U || header.max_cluster_size > 1'000'000U) {
        throw std::runtime_error("smap: invalid max_cluster_size");
    }
    return header;
}

[[nodiscard]] std::string encode_graph_section(const Graph& graph,
                                               std::uint64_t& edge_entries) {
    Writer writer;
    const std::uint32_t n = static_cast<std::uint32_t>(graph.size());
    writer.u32(n);
    for (std::uint32_t v = 0; v < n; ++v) {
        writer.str(graph.name(v));
    }
    for (std::uint32_t v = 0; v < n; ++v) {
        writer.u8(static_cast<std::uint8_t>(graph.kind(v)));
    }

    std::vector<std::uint64_t> offsets(static_cast<std::size_t>(n) + 1U, 0);
    for (std::uint32_t v = 0; v < n; ++v) {
        offsets[static_cast<std::size_t>(v) + 1U] =
            offsets[v] + graph.edges(v).size();
    }
    edge_entries = offsets[n];
    for (std::uint32_t v = 0; v <= n; ++v) {
        writer.u64(offsets[v]);
    }
    for (std::uint32_t v = 0; v < n; ++v) {
        for (const Edge& edge : graph.edges(v)) {
            writer.u32(edge.to);
            writer.u32(edge.weight);
        }
    }
    return writer.take();
}

[[nodiscard]] NodeKind decode_kind(std::uint8_t raw) {
    switch (raw) {
    case static_cast<std::uint8_t>(NodeKind::Planet):
        return NodeKind::Planet;
    case static_cast<std::uint8_t>(NodeKind::RelayGate):
        return NodeKind::RelayGate;
    case static_cast<std::uint8_t>(NodeKind::Satellite):
        return NodeKind::Satellite;
    default:
        throw std::runtime_error("smap: unknown node kind");
    }
}

[[nodiscard]] Graph decode_graph_section(Reader& reader,
                                         const Header& header) {
    const std::uint32_t n = reader.u32();
    if (n != header.node_count) {
        throw std::runtime_error("smap: node count mismatch");
    }
    std::vector<std::string> names(n);
    for (std::uint32_t v = 0; v < n; ++v) {
        names[v] = reader.str();
    }
    std::vector<NodeKind> kinds(n);
    for (std::uint32_t v = 0; v < n; ++v) {
        kinds[v] = decode_kind(reader.u8());
    }

    std::vector<std::uint64_t> offsets(static_cast<std::size_t>(n) + 1U, 0);
    for (std::uint32_t v = 0; v <= n; ++v) {
        offsets[v] = reader.u64();
        if (v > 0U && offsets[v] < offsets[v - 1U]) {
            throw std::runtime_error("smap: non-monotonic edge offsets");
        }
    }
    if (offsets[0] != 0U || offsets[n] != header.edge_count) {
        throw std::runtime_error("smap: edge count mismatch");
    }
    if (header.edge_count > static_cast<std::uint64_t>(reader.remaining() / 8U)) {
        throw std::runtime_error("smap: truncated edge table");
    }

    std::vector<std::vector<Edge>> adjacency(n);
    for (std::uint32_t v = 0; v < n; ++v) {
        const std::uint64_t count = offsets[static_cast<std::size_t>(v) + 1U] -
                                    offsets[v];
        if (count > static_cast<std::uint64_t>(n)) {
            throw std::runtime_error("smap: impossible node degree");
        }
        adjacency[v].reserve(static_cast<std::size_t>(count));
        for (std::uint64_t i = 0; i < count; ++i) {
            const std::uint32_t to = reader.u32();
            const std::uint32_t weight = reader.u32();
            if (to >= n || to == v || weight == INF) {
                throw std::runtime_error("smap: invalid edge entry");
            }
            adjacency[v].push_back(Edge{to, weight});
        }
    }
    return Graph::from_adjacency(std::move(names), std::move(adjacency),
                                 std::move(kinds));
}

void write_u32_vector(Writer& writer, const std::vector<std::uint32_t>& values) {
    writer.u32(static_cast<std::uint32_t>(values.size()));
    for (const std::uint32_t value : values) {
        writer.u32(value);
    }
}

void read_u32_vector(Reader& reader, std::vector<std::uint32_t>& values,
                     std::size_t limit) {
    const std::uint32_t count = reader.u32();
    if (count > limit || reader.remaining() < static_cast<std::size_t>(count) * 4U) {
        throw std::runtime_error("smap: invalid vector length");
    }
    values.resize(count);
    for (std::uint32_t& value : values) {
        value = reader.u32();
    }
}

} // namespace

std::string encode_smap_map(const RoutingMap& map) {
    const std::size_t n = map.graph().size();
    Writer writer;

    writer.u32(static_cast<std::uint32_t>(map.systems_.size()));
    for (const SolarSystemInfo& info : map.systems_) {
        write_u32_vector(writer, info.planets);
        write_u32_vector(writer, info.gates);
        write_u32_vector(writer, info.nodes);
        writer.u32(static_cast<std::uint32_t>(info.gate_indices.size()));
        for (const std::size_t index : info.gate_indices) {
            writer.u64(index);
        }
        const std::uint32_t m = static_cast<std::uint32_t>(info.nodes.size());
        writer.u32(m);
        for (std::size_t row = 0; row < info.dist.size(); ++row) {
            for (std::size_t column = 0; column < info.dist[row].size(); ++column) {
                writer.u64(info.dist[row][column]);
            }
        }
        for (std::size_t row = 0; row < info.next.size(); ++row) {
            for (std::size_t column = 0; column < info.next[row].size(); ++column) {
                writer.u32(info.next[row][column]);
            }
        }
    }

    writer.u32(static_cast<std::uint32_t>(map.gates_.size()));
    for (const std::uint32_t gate : map.gates_) {
        writer.u32(gate);
    }
    writer.u32(static_cast<std::uint32_t>(n));
    for (const std::int32_t index : map.gate_index_) {
        writer.i32(index);
    }
    for (const std::uint8_t flag : map.satellite_) {
        writer.u8(flag);
    }
    for (const std::uint32_t host : map.satellite_host_) {
        writer.u32(host);
    }
    for (const Weight orbit : map.satellite_orbit_) {
        writer.u32(orbit);
    }
    for (const std::int32_t system : map.system_of_) {
        writer.i32(system);
    }
    for (const std::int32_t position : map.local_pos_) {
        writer.i32(position);
    }
    writer.u32(static_cast<std::uint32_t>(map.landmark_gates_.size()));
    for (const std::size_t gate : map.landmark_gates_) {
        writer.u64(gate);
    }
    for (const std::vector<std::uint64_t>& row : map.gate_dist_) {
        for (const std::uint64_t distance : row) {
            writer.u64(distance);
        }
    }
    return writer.take();
}

RoutingMap decode_smap_map(const Graph& graph, const MapOptions& options,
                           std::string_view bytes) {
    Reader reader(bytes);
    RoutingMap map(graph, options);
    const std::size_t n = graph.size();
    const std::uint32_t system_count = reader.u32();
    if (system_count == 0U || system_count > n) {
        throw std::runtime_error("smap: invalid system count in payload");
    }
    map.systems_.reserve(system_count);
    for (std::uint32_t sid = 0; sid < system_count; ++sid) {
        SolarSystemInfo info;
        read_u32_vector(reader, info.planets, n);
        read_u32_vector(reader, info.gates, n);
        read_u32_vector(reader, info.nodes, n);
        const std::uint32_t gate_index_count = reader.u32();
        if (gate_index_count > n ||
            reader.remaining() < static_cast<std::size_t>(gate_index_count) * 8U) {
            throw std::runtime_error("smap: invalid gate index table");
        }
        info.gate_indices.resize(gate_index_count);
        for (std::size_t& index : info.gate_indices) {
            index = static_cast<std::size_t>(reader.u64());
        }
        const std::uint32_t m = reader.u32();
        if (m == 0U || m != info.nodes.size() ||
            m > options.max_cluster_size) {
            throw std::runtime_error("smap: invalid system matrix");
        }
        const std::uint64_t matrix_bytes = static_cast<std::uint64_t>(m) * m * 12U;
        if (matrix_bytes > reader.remaining()) {
            throw std::runtime_error("smap: truncated system matrix");
        }
        info.dist.assign(m, std::vector<std::uint64_t>(m, INF_COST));
        info.next.assign(m, std::vector<std::uint32_t>(m, NO_NODE));
        for (auto& row : info.dist) {
            reader.u64_block(row.data(), row.size());
        }
        for (auto& row : info.next) {
            for (std::uint32_t& value : row) {
                value = reader.u32();
            }
        }
        for (const std::uint32_t node : info.nodes) {
            if (node >= n) {
                throw std::runtime_error("smap: system node is out of range");
            }
        }
        for (const std::size_t index : info.gate_indices) {
            if (index >= graph.size()) {
                throw std::runtime_error("smap: gate index is out of range");
            }
        }
        map.systems_.push_back(std::move(info));
    }

    const std::uint32_t gate_count = reader.u32();
    if (gate_count > n) {
        throw std::runtime_error("smap: invalid gate count in payload");
    }
    map.gates_.resize(gate_count);
    for (std::uint32_t& gate : map.gates_) {
        gate = reader.u32();
        if (gate >= n || graph.kind(gate) != NodeKind::RelayGate) {
            throw std::runtime_error("smap: invalid relay gate");
        }
    }
    for (const SolarSystemInfo& info : map.systems_) {
        for (const std::size_t index : info.gate_indices) {
            if (index >= gate_count) {
                throw std::runtime_error("smap: system gate index is out of range");
            }
        }
    }
    const std::uint32_t table_size = reader.u32();
    if (table_size != n) {
        throw std::runtime_error("smap: gate table size mismatch");
    }
    map.gate_index_.assign(n, -1);
    for (std::int32_t& index : map.gate_index_) {
        index = reader.i32();
        if (index < -1 ||
            (index >= 0 && static_cast<std::uint32_t>(index) >= gate_count)) {
            throw std::runtime_error("smap: invalid gate index");
        }
    }
    for (std::uint8_t& flag : map.satellite_) {
        flag = reader.u8();
        if (flag > 1U) {
            throw std::runtime_error("smap: invalid satellite flag");
        }
    }
    for (std::uint32_t& host : map.satellite_host_) {
        host = reader.u32();
        if (host != NO_NODE && host >= n) {
            throw std::runtime_error("smap: invalid satellite host");
        }
    }
    for (Weight& orbit : map.satellite_orbit_) {
        orbit = reader.u32();
    }
    for (std::int32_t& system : map.system_of_) {
        system = reader.i32();
        if (system < -1 || system >= static_cast<std::int32_t>(system_count)) {
            throw std::runtime_error("smap: invalid node system id");
        }
    }
    for (std::int32_t& position : map.local_pos_) {
        position = reader.i32();
        if (position < -1) {
            throw std::runtime_error("smap: invalid local position");
        }
    }

    const std::uint32_t landmark_count = reader.u32();
    if (landmark_count > gate_count) {
        throw std::runtime_error("smap: invalid landmark count");
    }
    map.landmark_gates_.resize(landmark_count);
    for (std::size_t& gate : map.landmark_gates_) {
        gate = static_cast<std::size_t>(reader.u64());
        if (gate >= gate_count) {
            throw std::runtime_error("smap: landmark is out of range");
        }
    }

    if (static_cast<std::uint64_t>(reader.remaining()) !=
        static_cast<std::uint64_t>(gate_count) * n * sizeof(std::uint64_t)) {
        throw std::runtime_error("smap: invalid gate distance table size");
    }
    map.gate_dist_.assign(gate_count, std::vector<std::uint64_t>(n, INF_COST));
    for (std::vector<std::uint64_t>& row : map.gate_dist_) {
        reader.u64_block(row.data(), row.size());
    }
    reader.expect_end();

    // Cross-check the redundant node tables against the systems.
    std::vector<std::uint8_t> seen_gate(gate_count, 0);
    for (std::size_t sid = 0; sid < map.systems_.size(); ++sid) {
        const SolarSystemInfo& info = map.systems_[sid];
        for (std::size_t position = 0; position < info.nodes.size(); ++position) {
            const std::uint32_t node = info.nodes[position];
            if (map.system_of_[node] != static_cast<std::int32_t>(sid) ||
                map.local_pos_[node] != static_cast<std::int32_t>(position)) {
                throw std::runtime_error("smap: inconsistent node system table");
            }
            const auto index = map.gate_index(node);
            if (index) {
                if (*index >= gate_count || seen_gate[*index] != 0U ||
                    map.gates_[*index] != node) {
                    throw std::runtime_error("smap: inconsistent gate table");
                }
                seen_gate[*index] = 1;
            }
        }
    }
    for (std::size_t index = 0; index < gate_count; ++index) {
        if (seen_gate[index] == 0U) {
            throw std::runtime_error("smap: gate is not part of a system");
        }
    }
    return map;
}

std::string serialize_smap(const Graph& graph, const RoutingMap& map) {
    std::uint64_t edge_entries = 0;
    std::string body = encode_graph_section(graph, edge_entries);
    body += encode_smap_map(map);

    Writer writer;
    writer.raw(kMagic);
    writer.u32(kVersion);
    writer.u32(static_cast<std::uint32_t>(graph.size()));
    writer.u64(edge_entries);
    writer.u32(static_cast<std::uint32_t>(map.system_count()));
    writer.u32(static_cast<std::uint32_t>(map.gate_count()));
    writer.u32(static_cast<std::uint32_t>(map.options().max_cluster_size));
    writer.u64(crc64(body));
    std::string file = writer.take();
    file += body;
    return file;
}

LoadedStarMap deserialize_smap(std::string_view bytes) {
    const Header header = parse_header(bytes);
    const std::string_view body = bytes.substr(kHeaderSize);
    if (crc64(body) != header.checksum) {
        throw std::runtime_error("smap: checksum mismatch");
    }
    Reader reader(body);
    Graph graph = decode_graph_section(reader, header);
    MapOptions options;
    options.max_cluster_size = header.max_cluster_size;
    RoutingMap map = decode_smap_map(graph, options, reader.rest());
    if (map.system_count() != header.system_count ||
        map.gate_count() != header.gate_count) {
        throw std::runtime_error("smap: header/map count mismatch");
    }
    return LoadedStarMap(std::move(graph), std::move(map));
}

void save_smap(const std::string& path, const Graph& graph,
               const RoutingMap& map) {
    const std::string bytes = serialize_smap(graph, map);
    write_file(path, bytes);
}

LoadedStarMap load_smap(const std::string& path) {
    const std::string bytes = read_file(path);
    return deserialize_smap(bytes);
}

LoadedStarMap::LoadedStarMap(Graph graph_value, RoutingMap map_value)
    : graph(std::move(graph_value)), map(std::move(map_value)) {
    map.graph_ = &graph;
}

LoadedStarMap::LoadedStarMap(LoadedStarMap&& other) noexcept
    : graph(std::move(other.graph)), map(std::move(other.map)) {
    map.graph_ = &graph;
}

LoadedStarMap& LoadedStarMap::operator=(LoadedStarMap&& other) noexcept {
    if (this != &other) {
        graph = std::move(other.graph);
        map = std::move(other.map);
        map.graph_ = &graph;
    }
    return *this;
}

std::string dump_star_map_text(const Graph& graph) {
    std::ostringstream out;
    out << "STARMAP " << kVersion << '\n';
    out << "nodes " << graph.size() << '\n';
    for (std::uint32_t v = 0; v < graph.size(); ++v) {
        out << "node " << v << ' ' << to_string(graph.kind(v)) << ' '
            << graph.name(v) << '\n';
    }
    std::size_t edges = 0;
    for (std::uint32_t v = 0; v < graph.size(); ++v) {
        for (const Edge& edge : graph.edges(v)) {
            if (edge.to > v) {
                ++edges;
            }
        }
    }
    out << "edges " << edges << '\n';
    for (std::uint32_t v = 0; v < graph.size(); ++v) {
        for (const Edge& edge : graph.edges(v)) {
            if (edge.to > v) {
                out << "edge " << v << ' ' << edge.to << ' ' << edge.weight
                    << '\n';
            }
        }
    }
    return out.str();
}

Graph parse_star_map_text(std::string_view text) {
    std::istringstream input{std::string(text)};
    std::string line;
    auto next_line = [&](std::string& out) -> bool {
        while (std::getline(input, out)) {
            if (!out.empty() && out.back() == '\r') {
                out.pop_back();
            }
            const auto first = out.find_first_not_of(" \t");
            if (first == std::string::npos || out[first] == '#') {
                continue;
            }
            return true;
        }
        return false;
    };

    if (!next_line(line)) {
        throw std::runtime_error("starmap text: empty input");
    }
    {
        std::istringstream header(line);
        std::string tag;
        std::uint32_t version = 0;
        header >> tag >> version;
        if (tag != "STARMAP" || version != kVersion) {
            throw std::runtime_error("starmap text: bad header");
        }
    }
    if (!next_line(line)) {
        throw std::runtime_error("starmap text: missing node count");
    }
    std::uint32_t node_count = 0;
    {
        std::istringstream header(line);
        std::string tag;
        header >> tag >> node_count;
        if (tag != "nodes" || node_count == 0U) {
            throw std::runtime_error("starmap text: bad node count");
        }
    }

    std::vector<std::string> names(node_count);
    std::vector<NodeKind> kinds(node_count, NodeKind::Planet);
    std::vector<std::uint8_t> seen(node_count, 0);
    for (std::uint32_t i = 0; i < node_count; ++i) {
        if (!next_line(line)) {
            throw std::runtime_error("starmap text: missing node line");
        }
        std::istringstream node(line);
        std::string tag;
        std::uint32_t id = 0;
        std::string kind;
        node >> tag >> id >> kind;
        std::string name;
        std::getline(node, name);
        const auto first = name.find_first_not_of(" \t");
        name = first == std::string::npos ? std::string{} : name.substr(first);
        if (tag != "node" || id >= node_count || name.empty() || seen[id] != 0U) {
            throw std::runtime_error("starmap text: bad node entry");
        }
        if (kind == "Planet") {
            kinds[id] = NodeKind::Planet;
        } else if (kind == "RelayGate") {
            kinds[id] = NodeKind::RelayGate;
        } else if (kind == "Satellite") {
            kinds[id] = NodeKind::Satellite;
        } else {
            throw std::runtime_error("starmap text: unknown node kind");
        }
        names[id] = std::move(name);
        seen[id] = 1;
    }

    if (!next_line(line)) {
        throw std::runtime_error("starmap text: missing edge count");
    }
    std::uint32_t edge_count = 0;
    {
        std::istringstream header(line);
        std::string tag;
        header >> tag >> edge_count;
        if (tag != "edges") {
            throw std::runtime_error("starmap text: bad edge count");
        }
    }
    Graph graph(std::move(names));
    for (std::uint32_t i = 0; i < node_count; ++i) {
        graph.set_kind(i, kinds[i]);
    }
    for (std::uint32_t i = 0; i < edge_count; ++i) {
        if (!next_line(line)) {
            throw std::runtime_error("starmap text: missing edge line");
        }
        std::istringstream edge(line);
        std::string tag;
        std::uint32_t a = 0;
        std::uint32_t b = 0;
        Weight weight = 0;
        edge >> tag >> a >> b >> weight;
        if (tag != "edge" || a >= node_count || b >= node_count || a == b ||
            weight == INF) {
            throw std::runtime_error("starmap text: bad edge entry");
        }
        graph.set_edge(a, b, weight);
    }
    return graph;
}

void save_star_map_text(const std::string& path, const Graph& graph) {
    const std::string text = dump_star_map_text(graph);
    write_file(path, text);
}

Graph load_star_map_text(const std::string& path) {
    return parse_star_map_text(read_file(path));
}

} // namespace city_tsp
