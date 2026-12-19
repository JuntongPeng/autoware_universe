#include "e2e_recorder/mcap_lite_writer.hpp"

#include <fcntl.h>
#include <unistd.h>
#include <zlib.h>

#include <algorithm>
#include <cstring>
#include <limits>
#include <map>
#include <sstream>
#include <string>
#include <vector>

namespace e2e::recorder
{

namespace
{

constexpr uint8_t kOpHeader = 0x01;
constexpr uint8_t kOpFooter = 0x02;
constexpr uint8_t kOpSchema = 0x03;
constexpr uint8_t kOpChannel = 0x04;
constexpr uint8_t kOpMessage = 0x05;
constexpr uint8_t kOpStatistics = 0x0B;
constexpr uint8_t kOpMetadata = 0x0C;
constexpr uint8_t kOpMetadataIndex = 0x0D;
constexpr uint8_t kOpSummaryOffset = 0x0E;
constexpr uint8_t kOpDataEnd = 0x0F;

uint32_t crc32_update(uint32_t crc, const uint8_t * data, std::size_t size)
{
  uLong cur = static_cast<uLong>(crc);
  std::size_t offset = 0;
  while (offset < size) {
    const std::size_t chunk =
      std::min(size - offset, static_cast<std::size_t>(std::numeric_limits<uInt>::max()));
    cur = ::crc32(cur, static_cast<const Bytef *>(data + offset), static_cast<uInt>(chunk));
    offset += chunk;
  }
  return static_cast<uint32_t>(cur);
}

bool read_u8(const std::vector<uint8_t> & buf, std::size_t & pos, uint8_t & out)
{
  if (pos + 1 > buf.size()) return false;
  out = buf[pos++];
  return true;
}

bool read_u16(const std::vector<uint8_t> & buf, std::size_t & pos, uint16_t & out)
{
  if (pos + 2 > buf.size()) return false;
  out = static_cast<uint16_t>(buf[pos]) | (static_cast<uint16_t>(buf[pos + 1]) << 8);
  pos += 2;
  return true;
}

bool read_u32(const std::vector<uint8_t> & buf, std::size_t & pos, uint32_t & out)
{
  if (pos + 4 > buf.size()) return false;
  out = static_cast<uint32_t>(buf[pos]) | (static_cast<uint32_t>(buf[pos + 1]) << 8) |
        (static_cast<uint32_t>(buf[pos + 2]) << 16) | (static_cast<uint32_t>(buf[pos + 3]) << 24);
  pos += 4;
  return true;
}

bool read_u64(const std::vector<uint8_t> & buf, std::size_t & pos, uint64_t & out)
{
  if (pos + 8 > buf.size()) return false;
  out = 0;
  for (int i = 0; i < 8; ++i) {
    out |= static_cast<uint64_t>(buf[pos + i]) << (i * 8);
  }
  pos += 8;
  return true;
}

bool read_str(const std::vector<uint8_t> & buf, std::size_t & pos, std::string & out)
{
  uint32_t len = 0;
  if (!read_u32(buf, pos, len)) return false;
  if (pos + len > buf.size()) return false;
  out.assign(reinterpret_cast<const char *>(buf.data() + pos), len);
  pos += len;
  return true;
}

bool read_map(
  const std::vector<uint8_t> & buf, std::size_t & pos, std::map<std::string, std::string> & out)
{
  uint32_t byte_len = 0;
  if (!read_u32(buf, pos, byte_len)) return false;
  if (pos + byte_len > buf.size()) return false;
  const std::size_t end = pos + byte_len;
  while (pos < end) {
    std::string k, v;
    if (!read_str(buf, pos, k) || !read_str(buf, pos, v)) return false;
    out.emplace(std::move(k), std::move(v));
  }
  return pos == end;
}

}  // namespace

McapLiteWriter::~McapLiteWriter()
{
  if (open_) {
    close(false, nullptr);
  }
}

void McapLiteWriter::append_u8(std::vector<uint8_t> & buf, uint8_t v)
{
  buf.push_back(v);
}

void McapLiteWriter::append_u16(std::vector<uint8_t> & buf, uint16_t v)
{
  buf.push_back(static_cast<uint8_t>(v & 0xFFu));
  buf.push_back(static_cast<uint8_t>((v >> 8) & 0xFFu));
}

void McapLiteWriter::append_u32(std::vector<uint8_t> & buf, uint32_t v)
{
  for (int i = 0; i < 4; ++i) {
    buf.push_back(static_cast<uint8_t>((v >> (i * 8)) & 0xFFu));
  }
}

void McapLiteWriter::append_u64(std::vector<uint8_t> & buf, uint64_t v)
{
  for (int i = 0; i < 8; ++i) {
    buf.push_back(static_cast<uint8_t>((v >> (i * 8)) & 0xFFu));
  }
}

void McapLiteWriter::append_str(std::vector<uint8_t> & buf, const std::string & s)
{
  append_u32(buf, static_cast<uint32_t>(s.size()));
  buf.insert(buf.end(), s.begin(), s.end());
}

void McapLiteWriter::append_bytes(std::vector<uint8_t> & buf, const std::vector<uint8_t> & b)
{
  append_u32(buf, static_cast<uint32_t>(b.size()));
  buf.insert(buf.end(), b.begin(), b.end());
}

void McapLiteWriter::append_map(
  std::vector<uint8_t> & buf, const std::map<std::string, std::string> & m)
{
  std::vector<uint8_t> entries;
  for (const auto & [k, v] : m) {
    append_str(entries, k);
    append_str(entries, v);
  }
  append_u32(buf, static_cast<uint32_t>(entries.size()));
  buf.insert(buf.end(), entries.begin(), entries.end());
}

std::vector<uint8_t> McapLiteWriter::encode_schema_body(const McapSchemaRecord & schema)
{
  std::vector<uint8_t> body;
  append_u16(body, schema.id);
  append_str(body, schema.name);
  append_str(body, schema.encoding);
  append_bytes(body, schema.data);
  return body;
}

std::vector<uint8_t> McapLiteWriter::encode_channel_body(const McapChannelRecord & channel)
{
  std::vector<uint8_t> body;
  append_u16(body, channel.id);
  append_u16(body, channel.schema_id);
  append_str(body, channel.topic);
  append_str(body, channel.message_encoding);
  append_map(body, channel.metadata);
  return body;
}

bool McapLiteWriter::write_raw(
  const uint8_t * data, std::size_t size, bool track_data_crc, bool track_summary_crc)
{
  if (!open_ || !ofs_.good()) return false;
  if (size > 0) {
    ofs_.write(reinterpret_cast<const char *>(data), static_cast<std::streamsize>(size));
    if (!ofs_.good()) return false;
    bytes_written_ += size;
    if (track_data_crc) {
      data_crc_ = crc32_update(data_crc_, data, size);
    }
    if (track_summary_crc) {
      summary_crc_ = crc32_update(summary_crc_, data, size);
    }
  }
  return true;
}

bool McapLiteWriter::write_record(
  uint8_t opcode, const std::vector<uint8_t> & body, bool track_data_crc, bool track_summary_crc,
  uint64_t * out_offset, uint64_t * out_total_len)
{
  if (out_offset) *out_offset = bytes_written_;
  std::vector<uint8_t> hdr;
  hdr.reserve(9);
  append_u8(hdr, opcode);
  append_u64(hdr, static_cast<uint64_t>(body.size()));
  if (!write_raw(hdr.data(), hdr.size(), track_data_crc, track_summary_crc)) return false;
  if (!write_raw(body.data(), body.size(), track_data_crc, track_summary_crc)) return false;
  if (out_total_len) *out_total_len = static_cast<uint64_t>(hdr.size() + body.size());
  return true;
}

bool McapLiteWriter::open(
  const std::string & path, const std::string & profile, const std::string & library,
  std::string * error)
{
  if (open_) {
    close(false, nullptr);
  }
  path_ = path;
  bytes_written_ = 0;
  data_crc_ = static_cast<uint32_t>(::crc32(0L, Z_NULL, 0));
  summary_crc_ = static_cast<uint32_t>(::crc32(0L, Z_NULL, 0));
  next_schema_id_ = 1;
  next_channel_id_ = 1;
  schemas_.clear();
  channels_.clear();
  channel_msg_counts_.clear();
  metadata_indexes_.clear();
  message_count_ = 0;
  message_start_time_ = 0;
  message_end_time_ = 0;
  has_messages_ = false;

  ofs_.open(path, std::ios::binary | std::ios::trunc);
  if (!ofs_.is_open()) {
    if (error) *error = "Failed to open MCAP output file: " + path;
    return false;
  }
  open_ = true;

  // Leading magic + Header are before the Data section (not included in data_section_crc).
  if (!write_raw(kMagic, sizeof(kMagic), false, false)) {
    if (error) *error = "Failed to write MCAP leading magic";
    return false;
  }
  std::vector<uint8_t> header_body;
  append_str(header_body, profile);
  append_str(header_body, library);
  if (!write_record(kOpHeader, header_body, false, false)) {
    if (error) *error = "Failed to write MCAP Header record";
    return false;
  }
  return true;
}

uint16_t McapLiteWriter::register_schema(
  const std::string & name, const std::string & encoding, const std::vector<uint8_t> & data,
  uint16_t explicit_id)
{
  if (!open_) return 0;
  const uint16_t id = (explicit_id != 0) ? explicit_id : next_schema_id_++;
  if (explicit_id >= next_schema_id_) {
    next_schema_id_ = static_cast<uint16_t>(explicit_id + 1);
  }
  McapSchemaRecord schema{id, name, encoding, data};
  const auto body = encode_schema_body(schema);
  if (!write_record(kOpSchema, body, true, false)) return 0;
  schemas_.push_back(std::move(schema));
  return id;
}

uint16_t McapLiteWriter::register_channel(
  uint16_t schema_id, const std::string & topic, const std::string & message_encoding,
  const std::map<std::string, std::string> & metadata, uint16_t explicit_id)
{
  if (!open_) return 0;
  const uint16_t id = (explicit_id != 0) ? explicit_id : next_channel_id_++;
  if (explicit_id >= next_channel_id_) {
    next_channel_id_ = static_cast<uint16_t>(explicit_id + 1);
  }
  McapChannelRecord ch{id, schema_id, topic, message_encoding, metadata};
  const auto body = encode_channel_body(ch);
  if (!write_record(kOpChannel, body, true, false)) return 0;
  channels_.push_back(std::move(ch));
  channel_msg_counts_[id] = 0;
  return id;
}

bool McapLiteWriter::write_message(
  uint16_t channel_id, uint32_t sequence, uint64_t log_time_ns, uint64_t publish_time_ns,
  const uint8_t * data, std::size_t size)
{
  if (!open_) return false;
  // Message record: opcode(1) + len(8) + channel_id(2) + seq(4) + log_time(8) + pub_time(8) + data
  const uint64_t body_len = 22ULL + static_cast<uint64_t>(size);
  std::vector<uint8_t> hdr;
  hdr.reserve(31);
  append_u8(hdr, kOpMessage);
  append_u64(hdr, body_len);
  append_u16(hdr, channel_id);
  append_u32(hdr, sequence);
  append_u64(hdr, log_time_ns);
  append_u64(hdr, publish_time_ns);
  if (!write_raw(hdr.data(), hdr.size(), true, false)) return false;
  if (size > 0 && data != nullptr) {
    if (!write_raw(data, size, true, false)) return false;
  }

  ++message_count_;
  ++channel_msg_counts_[channel_id];
  if (!has_messages_) {
    message_start_time_ = log_time_ns;
    message_end_time_ = log_time_ns;
    has_messages_ = true;
  } else {
    message_start_time_ = std::min(message_start_time_, log_time_ns);
    message_end_time_ = std::max(message_end_time_, log_time_ns);
  }
  return true;
}

bool McapLiteWriter::write_metadata(
  const std::string & name, const std::map<std::string, std::string> & metadata)
{
  if (!open_) return false;
  std::vector<uint8_t> body;
  append_str(body, name);
  append_map(body, metadata);
  uint64_t rec_offset = 0;
  uint64_t rec_len = 0;
  if (!write_record(kOpMetadata, body, true, false, &rec_offset, &rec_len)) return false;
  metadata_indexes_.push_back({rec_offset, rec_len, name});
  return true;
}

bool McapLiteWriter::close(bool do_fsync, std::string * error)
{
  if (!open_) return true;

  // 1. DataEnd (closes Data section; data_section_crc covers end of Header .. before DataEnd).
  std::vector<uint8_t> data_end_body;
  append_u32(data_end_body, data_crc_);
  bool ok = write_record(kOpDataEnd, data_end_body, false, false);

  // 2. Summary section (covered by summary_crc).
  summary_crc_ = static_cast<uint32_t>(::crc32(0L, Z_NULL, 0));
  const uint64_t summary_start = bytes_written_;

  // Schemas group.
  const uint64_t schema_group_start = bytes_written_;
  for (const auto & s : schemas_) {
    ok = ok && write_record(kOpSchema, encode_schema_body(s), false, true);
  }
  const uint64_t schema_group_len = bytes_written_ - schema_group_start;

  // Channels group.
  const uint64_t channel_group_start = bytes_written_;
  for (const auto & c : channels_) {
    ok = ok && write_record(kOpChannel, encode_channel_body(c), false, true);
  }
  const uint64_t channel_group_len = bytes_written_ - channel_group_start;

  // MetadataIndex group.
  const uint64_t meta_idx_group_start = bytes_written_;
  for (const auto & mi : metadata_indexes_) {
    std::vector<uint8_t> body;
    append_u64(body, mi.offset);
    append_u64(body, mi.length);
    append_str(body, mi.name);
    ok = ok && write_record(kOpMetadataIndex, body, false, true);
  }
  const uint64_t meta_idx_group_len = bytes_written_ - meta_idx_group_start;

  // Statistics record.
  const uint64_t stats_group_start = bytes_written_;
  {
    std::vector<uint8_t> body;
    append_u64(body, message_count_);
    append_u16(body, static_cast<uint16_t>(schemas_.size()));
    append_u32(body, static_cast<uint32_t>(channels_.size()));
    append_u32(body, 0U);  // attachment_count
    append_u32(body, static_cast<uint32_t>(metadata_indexes_.size()));
    append_u32(body, 0U);  // chunk_count (uncompressed direct message records)
    append_u64(body, message_start_time_);
    append_u64(body, message_end_time_);

    std::vector<uint8_t> ch_map;
    std::vector<std::pair<uint16_t, uint64_t>> sorted_counts(
      channel_msg_counts_.begin(), channel_msg_counts_.end());
    std::sort(sorted_counts.begin(), sorted_counts.end());
    for (const auto & [ch_id, cnt] : sorted_counts) {
      append_u16(ch_map, ch_id);
      append_u64(ch_map, cnt);
    }
    append_bytes(body, ch_map);
    ok = ok && write_record(kOpStatistics, body, false, true);
  }
  const uint64_t stats_group_len = bytes_written_ - stats_group_start;

  // 3. SummaryOffset section (also covered by summary_crc).
  const uint64_t summary_offset_start = bytes_written_;
  auto write_summary_offset = [&](uint8_t group_op, uint64_t start, uint64_t len) {
    if (len == 0) return;
    std::vector<uint8_t> body;
    append_u8(body, group_op);
    append_u64(body, start);
    append_u64(body, len);
    ok = ok && write_record(kOpSummaryOffset, body, false, true);
  };
  write_summary_offset(kOpSchema, schema_group_start, schema_group_len);
  write_summary_offset(kOpChannel, channel_group_start, channel_group_len);
  write_summary_offset(kOpMetadataIndex, meta_idx_group_start, meta_idx_group_len);
  write_summary_offset(kOpStatistics, stats_group_start, stats_group_len);

  // 4. Footer: summary_crc covers from summary_start through end of summary_offset_start field.
  std::vector<uint8_t> footer_prefix;
  footer_prefix.reserve(25);
  append_u8(footer_prefix, kOpFooter);
  append_u64(footer_prefix, 20ULL);  // summary_start(8) + summary_offset_start(8) + summary_crc(4)
  append_u64(footer_prefix, summary_start);
  append_u64(footer_prefix, summary_offset_start);
  ok = ok && write_raw(footer_prefix.data(), footer_prefix.size(), false, true);

  std::vector<uint8_t> footer_crc_bytes;
  append_u32(footer_crc_bytes, summary_crc_);
  ok = ok && write_raw(footer_crc_bytes.data(), footer_crc_bytes.size(), false, false);

  // 5. Trailing magic.
  ok = ok && write_raw(kMagic, sizeof(kMagic), false, false);

  ofs_.flush();
  ok = ok && ofs_.good();
  ofs_.close();
  open_ = false;

  if (do_fsync && ok) {
    fd_ = ::open(path_.c_str(), O_RDONLY);
    if (fd_ >= 0) {
      if (::fsync(fd_) != 0) {
        ok = false;
      }
      ::close(fd_);
      fd_ = -1;
    }
  }
  if (!ok && error) {
    *error = "Failed while finalizing MCAP file: " + path_;
  }
  return ok;
}

McapValidationSummary McapLiteWriter::validate_file(const std::string & path)
{
  McapValidationSummary res;
  std::ifstream ifs(path, std::ios::binary | std::ios::ate);
  if (!ifs.is_open()) {
    res.error = "Cannot open file: " + path;
    return res;
  }
  const auto file_size = ifs.tellg();
  if (file_size < 16) {
    res.error = "File smaller than MCAP magic header+footer";
    return res;
  }
  std::vector<uint8_t> buf(static_cast<std::size_t>(file_size));
  ifs.seekg(0, std::ios::beg);
  ifs.read(reinterpret_cast<char *>(buf.data()), file_size);
  if (!ifs.good()) {
    res.error = "Failed to read file bytes";
    return res;
  }

  if (std::memcmp(buf.data(), kMagic, sizeof(kMagic)) != 0) {
    res.error = "Invalid leading MCAP magic";
    return res;
  }
  if (std::memcmp(buf.data() + buf.size() - sizeof(kMagic), kMagic, sizeof(kMagic)) != 0) {
    res.error = "Invalid trailing MCAP magic";
    return res;
  }

  std::size_t pos = sizeof(kMagic);
  const std::size_t end_before_magic = buf.size() - sizeof(kMagic);

  // Parse Header record.
  uint8_t op = 0;
  uint64_t len = 0;
  if (!read_u8(buf, pos, op) || !read_u64(buf, pos, len) || op != kOpHeader || pos + len > end_before_magic) {
    res.error = "Missing or malformed MCAP Header record";
    return res;
  }
  const std::size_t header_end = pos + static_cast<std::size_t>(len);
  std::size_t hpos = pos;
  if (!read_str(buf, hpos, res.profile) || !read_str(buf, hpos, res.library)) {
    res.error = "Malformed Header string fields";
    return res;
  }
  pos = header_end;
  const std::size_t data_section_start = pos;

  bool saw_data_end = false;
  bool saw_stats = false;
  bool saw_footer = false;
  uint64_t summary_start = 0;
  uint64_t footer_crc_offset = 0;

  while (pos < end_before_magic) {
    const std::size_t rec_start = pos;
    if (!read_u8(buf, pos, op) || !read_u64(buf, pos, len) || pos + len > end_before_magic) {
      res.error = "Truncated record at offset " + std::to_string(rec_start);
      return res;
    }
    const std::size_t body_start = pos;
    const std::size_t body_end = pos + static_cast<std::size_t>(len);

    if (!saw_data_end) {
      if (op == kOpSchema) {
        ++res.schema_count;
      } else if (op == kOpChannel) {
        ++res.channel_count;
        std::size_t cpos = body_start;
        uint16_t ch_id = 0, sch_id = 0;
        std::string topic, enc;
        if (!read_u16(buf, cpos, ch_id) || !read_u16(buf, cpos, sch_id) ||
            !read_str(buf, cpos, topic) || !read_str(buf, cpos, enc)) {
          res.error = "Malformed Channel record";
          return res;
        }
        res.topics.push_back(topic);
      } else if (op == kOpMessage) {
        if (len < 22) {
          res.error = "Malformed Message record length";
          return res;
        }
        ++res.message_count;
      } else if (op == kOpMetadata) {
        ++res.metadata_count;
        std::size_t mpos = body_start;
        std::string name;
        std::map<std::string, std::string> meta;
        if (!read_str(buf, mpos, name) || !read_map(buf, mpos, meta)) {
          res.error = "Malformed Metadata record";
          return res;
        }
        if (name == "e2e.shadow_session.v1") {
          res.has_shadow_session_metadata = true;
          res.shadow_session_metadata = std::move(meta);
        }
      } else if (op == kOpDataEnd) {
        std::size_t dpos = body_start;
        if (!read_u32(buf, dpos, res.data_section_crc)) {
          res.error = "Malformed DataEnd record";
          return res;
        }
        res.computed_data_crc = crc32_update(
          static_cast<uint32_t>(::crc32(0L, Z_NULL, 0)),
          buf.data() + data_section_start, rec_start - data_section_start);
        if (res.data_section_crc != res.computed_data_crc) {
          res.error = "DataEnd CRC32 mismatch";
          return res;
        }
        saw_data_end = true;
        summary_start = body_end;
      }
    } else {
      if (op == kOpStatistics) {
        saw_stats = true;
        std::size_t spos = body_start;
        uint64_t msg_cnt = 0;
        uint16_t sch_cnt = 0;
        uint32_t ch_cnt = 0, att_cnt = 0, meta_cnt = 0, chunk_cnt = 0;
        if (!read_u64(buf, spos, msg_cnt) || !read_u16(buf, spos, sch_cnt) ||
            !read_u32(buf, spos, ch_cnt) || !read_u32(buf, spos, att_cnt) ||
            !read_u32(buf, spos, meta_cnt) || !read_u32(buf, spos, chunk_cnt) ||
            !read_u64(buf, spos, res.message_start_time) ||
            !read_u64(buf, spos, res.message_end_time)) {
          res.error = "Malformed Statistics record";
          return res;
        }
        if (msg_cnt != res.message_count || sch_cnt != res.schema_count ||
            ch_cnt != res.channel_count || meta_cnt != res.metadata_count) {
          res.error = "Statistics counts disagree with Data section records";
          return res;
        }
      } else if (op == kOpFooter) {
        std::size_t fpos = body_start;
        uint64_t f_summary_start = 0, f_summary_offset_start = 0;
        if (!read_u64(buf, fpos, f_summary_start) ||
            !read_u64(buf, fpos, f_summary_offset_start) ||
            !read_u32(buf, fpos, res.summary_crc)) {
          res.error = "Malformed Footer record";
          return res;
        }
        if (f_summary_start != summary_start) {
          res.error = "Footer summary_start mismatch";
          return res;
        }
        footer_crc_offset = body_start + 16;
        res.computed_summary_crc = crc32_update(
          static_cast<uint32_t>(::crc32(0L, Z_NULL, 0)),
          buf.data() + summary_start, footer_crc_offset - summary_start);
        if (res.summary_crc != res.computed_summary_crc) {
          res.error = "Footer summary CRC32 mismatch";
          return res;
        }
        saw_footer = true;
      }
    }
    pos = body_end;
  }

  if (!saw_data_end || !saw_stats || !saw_footer) {
    res.error = "Missing DataEnd, Statistics, or Footer record";
    return res;
  }
  res.valid = true;
  return res;
}

}  // namespace e2e::recorder
