#ifndef E2E_RECORDER__MCAP_LITE_WRITER_HPP_
#define E2E_RECORDER__MCAP_LITE_WRITER_HPP_

#include <cstdint>
#include <fstream>
#include <map>
#include <string>
#include <unordered_map>
#include <vector>

namespace e2e::recorder
{

struct McapSchemaRecord
{
  uint16_t id{0};
  std::string name;
  std::string encoding;
  std::vector<uint8_t> data;
};

struct McapChannelRecord
{
  uint16_t id{0};
  uint16_t schema_id{0};
  std::string topic;
  std::string message_encoding;
  std::map<std::string, std::string> metadata;
};

struct McapValidationSummary
{
  bool valid{false};
  std::string error;
  std::string profile;
  std::string library;
  uint64_t message_count{0};
  uint16_t schema_count{0};
  uint32_t channel_count{0};
  uint32_t metadata_count{0};
  uint64_t message_start_time{0};
  uint64_t message_end_time{0};
  uint32_t data_section_crc{0};
  uint32_t computed_data_crc{0};
  uint32_t summary_crc{0};
  uint32_t computed_summary_crc{0};
  bool has_shadow_session_metadata{false};
  std::map<std::string, std::string> shadow_session_metadata;
  std::vector<std::string> topics;
};

/// Minimal, zero-external-dependency MCAP v0 binary writer (uses zlib CRC32).
/// Writes Header -> Data (Schemas, Channels, Messages, Metadata) -> DataEnd
/// -> Summary (Schemas, Channels, Statistics, MetadataIndexes, SummaryOffsets)
/// -> Footer -> trailing magic.
class McapLiteWriter
{
public:
  McapLiteWriter() = default;
  ~McapLiteWriter();

  McapLiteWriter(const McapLiteWriter &) = delete;
  McapLiteWriter & operator=(const McapLiteWriter &) = delete;

  bool open(
    const std::string & path, const std::string & profile = "ros2",
    const std::string & library = "e2e_mcap_lite/1.0", std::string * error = nullptr);

  bool is_open() const { return open_; }
  const std::string & path() const { return path_; }
  uint64_t bytes_written() const { return bytes_written_; }
  uint64_t message_count() const { return message_count_; }

  uint16_t register_schema(
    const std::string & name, const std::string & encoding,
    const std::vector<uint8_t> & data, uint16_t explicit_id = 0);

  uint16_t register_channel(
    uint16_t schema_id, const std::string & topic, const std::string & message_encoding,
    const std::map<std::string, std::string> & metadata = {}, uint16_t explicit_id = 0);

  bool write_message(
    uint16_t channel_id, uint32_t sequence, uint64_t log_time_ns, uint64_t publish_time_ns,
    const uint8_t * data, std::size_t size);

  bool write_metadata(
    const std::string & name, const std::map<std::string, std::string> & metadata);

  /// Finalizes DataEnd, Summary, Footer, trailing magic, and flushes/fsyncs to disk.
  bool close(bool do_fsync = true, std::string * error = nullptr);

  /// Validates an MCAP v0 file on disk including leading/trailing magic, DataEnd CRC32,
  /// Summary CRC32, Statistics, Metadata, and Channels.
  static McapValidationSummary validate_file(const std::string & path);

  /// Public MCAP v0 magic constant: "\x89MCAP0\r\n" (8 bytes).
  static constexpr uint8_t kMagic[8] = {0x89, 'M', 'C', 'A', 'P', '0', '\r', '\n'};

private:
  struct MetadataIndexEntry
  {
    uint64_t offset{0};
    uint64_t length{0};
    std::string name;
  };

  bool write_raw(const uint8_t * data, std::size_t size, bool track_data_crc, bool track_summary_crc);
  bool write_record(
    uint8_t opcode, const std::vector<uint8_t> & body, bool track_data_crc, bool track_summary_crc,
    uint64_t * out_offset = nullptr, uint64_t * out_total_len = nullptr);

  static void append_u8(std::vector<uint8_t> & buf, uint8_t v);
  static void append_u16(std::vector<uint8_t> & buf, uint16_t v);
  static void append_u32(std::vector<uint8_t> & buf, uint32_t v);
  static void append_u64(std::vector<uint8_t> & buf, uint64_t v);
  static void append_str(std::vector<uint8_t> & buf, const std::string & s);
  static void append_bytes(std::vector<uint8_t> & buf, const std::vector<uint8_t> & b);
  static void append_map(
    std::vector<uint8_t> & buf, const std::map<std::string, std::string> & m);

  static std::vector<uint8_t> encode_schema_body(const McapSchemaRecord & schema);
  static std::vector<uint8_t> encode_channel_body(const McapChannelRecord & channel);

  bool open_{false};
  std::string path_;
  std::ofstream ofs_;
  int fd_{-1};
  uint64_t bytes_written_{0};
  uint32_t data_crc_{0};
  uint32_t summary_crc_{0};

  uint16_t next_schema_id_{1};
  uint16_t next_channel_id_{1};
  std::vector<McapSchemaRecord> schemas_;
  std::vector<McapChannelRecord> channels_;
  std::unordered_map<uint16_t, uint64_t> channel_msg_counts_;
  std::vector<MetadataIndexEntry> metadata_indexes_;

  uint64_t message_count_{0};
  uint64_t message_start_time_{0};
  uint64_t message_end_time_{0};
  bool has_messages_{false};
};

}  // namespace e2e::recorder

#endif  // E2E_RECORDER__MCAP_LITE_WRITER_HPP_
