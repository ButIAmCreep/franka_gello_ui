#include <mcap/reader.hpp>
#include <mcap/writer.hpp>
#include <cstdint>
#include <iostream>
#include <fcntl.h>
#include <unistd.h>
#include <cerrno>
#include <cstring>
#include <string>
#include <unordered_map>

// ROS 2 CDR encodes a leading builtin_interfaces/Time after the 4-byte
// encapsulation header for these message types. Other types are deliberately
// left at receive time: TF can have several stamps, and String has none.
static bool has_leading_stamp(const std::string& type) {
  return type == "sensor_msgs/msg/JointState" || type == "sensor_msgs/msg/Image" ||
         type == "sensor_msgs/msg/CompressedImage" || type == "sensor_msgs/msg/CameraInfo" ||
         type == "diagnostic_msgs/msg/DiagnosticArray" || type == "foxglove_msgs/msg/CompressedVideo";
}
static uint32_t word(const std::byte* p, bool little) {
  uint32_t x = 0;
  for (int i = 0; i < 4; ++i) x |= uint32_t(std::to_integer<uint8_t>(p[i])) << (little ? 8*i : 8*(3-i));
  return x;
}
static bool stamp(const mcap::Message& msg, uint64_t& result) {
  if (msg.dataSize < 12 || msg.data[0] != std::byte{0} ||
      (msg.data[1] != std::byte{0} && msg.data[1] != std::byte{1})) return false;
  bool little = msg.data[1] == std::byte{1};
  uint32_t sec = word(msg.data+4,little), nsec = word(msg.data+8,little);
  if (sec == 0 || sec > INT32_MAX || nsec >= 1000000000U) return false;
  result = uint64_t(sec)*1000000000ULL+nsec;
  return true;
}
int main(int argc,char** argv) {
  if (argc!=3) { std::cerr << "usage: mcap_retime INPUT OUTPUT\n"; return 2; }
  mcap::McapReader reader; auto status=reader.open(argv[1]);
  if (!status.ok()) { std::cerr << status.message << '\n'; return 1; }
  bool summary_error = false;
  status = reader.readSummary(mcap::ReadSummaryMethod::NoFallbackScan,
      [&](const mcap::Status& problem) { std::cerr << problem.message << '\n'; summary_error = true; });
  if (!status.ok() || summary_error || !reader.statistics() || !reader.header() ||
      reader.header()->profile != "ros2") {
    std::cerr << "Input must have a readable ROS 2 MCAP summary and statistics\n";
    return 1;
  }
  const auto source_stats = *reader.statistics();
  // Never overwrite the input or any existing file, even through a hard link.
  int output_fd = ::open(argv[2], O_WRONLY | O_CREAT | O_EXCL, 0600);
  if (output_fd < 0) { std::cerr << "Cannot create new output: " << std::strerror(errno) << '\n'; return 1; }
  ::close(output_fd);
  mcap::McapWriter writer; mcap::McapWriterOptions options("ros2");
  options.noChunkCRC=false; options.noSummaryCRC=false; options.forceCompression=true;
  status=writer.open(argv[2],options);
  if (!status.ok()) { std::cerr << status.message << '\n'; ::unlink(argv[2]); return 1; }
  std::unordered_map<mcap::SchemaId,mcap::SchemaId> schemas;
  std::unordered_map<mcap::ChannelId,mcap::ChannelId> channels;
  for (const auto& entry : reader.schemas()) {
    auto schema = *entry.second;
    writer.addSchema(schema);
    schemas[entry.first] = schema.id;
  }
  for (const auto& entry : reader.channels()) {
    auto channel = *entry.second;
    if (!schemas.count(channel.schemaId)) {
      std::cerr << "Channel references a missing schema\n";
      writer.terminate(); ::unlink(argv[2]); return 1;
    }
    channel.schemaId = schemas[channel.schemaId];
    writer.addChannel(channel);
    channels[entry.first] = channel.id;
  }
  std::unordered_map<mcap::ChannelId, uint64_t> last_capture_time;
  size_t retimed=0, unstamped=0; bool failed=false;
  auto problem=[&](const mcap::Status& s) { std::cerr << s.message << '\n'; failed=true; };
  for (const auto& view: reader.readMessages(problem)) {
    if (failed) break;
    if (!view.schema || !view.channel || view.channel->messageEncoding != "cdr") { std::cerr<<"Missing schema or non-CDR channel\n"; failed=true; break; }
    auto old_channel=view.channel->id;
    if (!channels.count(old_channel) || !schemas.count(view.schema->id)) {
      std::cerr << "Message channel or schema missing from summary\n"; failed=true; break;
    }
    auto message=view.message; message.channelId=channels[old_channel];
    if (has_leading_stamp(view.schema->name)) {
      if (!stamp(message,message.publishTime)) { std::cerr << "Invalid or missing source timestamp: " << view.channel->topic << '\n'; failed=true; break; }
      auto previous = last_capture_time.find(old_channel);
      if (previous != last_capture_time.end() && message.publishTime <= previous->second) {
        std::cerr << "Non-increasing source timestamps: " << view.channel->topic << '\n'; failed = true; break;
      }
      last_capture_time[old_channel] = message.publishTime;
      ++retimed;
    } else if (view.schema->name == "tf2_msgs/msg/TFMessage" ||
               view.schema->name == "std_msgs/msg/String" ||
               view.schema->name == "action_msgs/msg/GoalStatusArray") {
      // Such messages have zero or multiple acquisition stamps. Preserve the
      // incoming MCAP time rather than inventing a single capture timestamp.
      ++unstamped;
    } else {
      std::cerr << "Unsupported source timestamp type: " << view.schema->name << '\n';
      failed=true; break;
    }
    status=writer.write(message);
    if (!status.ok()) { std::cerr<<status.message<<'\n'; failed=true; break; }
  }
  // Attachments and metadata are top-level data-section records; copy them
  // separately because readMessages() exposes messages only.
  size_t attachment_count = 0, metadata_count = 0;
  if (!failed) {
    mcap::RecordReader records(*reader.dataSource(), 8);
    bool found_end = false;
    while (auto record = records.next()) {
      if (record->opcode == mcap::OpCode::DataEnd) { found_end = true; break; }
      if (record->opcode == mcap::OpCode::Metadata) {
        mcap::Metadata metadata;
        status = mcap::McapReader::ParseMetadata(*record, &metadata);
        if (status.ok()) status = writer.write(metadata);
        ++metadata_count;
      } else if (record->opcode == mcap::OpCode::Attachment) {
        mcap::Attachment attachment;
        status = mcap::McapReader::ParseAttachment(*record, &attachment);
        if (status.ok()) status = writer.write(attachment);
        ++attachment_count;
      } else if (static_cast<uint8_t>(record->opcode) > static_cast<uint8_t>(mcap::OpCode::DataEnd)) {
        std::cerr << "Unsupported MCAP extension record\n"; failed = true; break;
      } else { continue; }
      if (!status.ok()) { std::cerr << status.message << '\n'; failed = true; break; }
    }
    if (!records.status().ok() || !found_end || attachment_count != source_stats.attachmentCount ||
        metadata_count != source_stats.metadataCount) {
      std::cerr << "Could not preserve all attachment or metadata records\n"; failed = true;
    }
  }
  if (retimed + unstamped != source_stats.messageCount) {
    std::cerr << "Message count differs from source summary\n"; failed = true;
  }
  if (failed) { writer.terminate(); ::unlink(argv[2]); return 1; }
  writer.close(); reader.close();
  std::cout << "retimed=" << retimed << " no_single_source_timestamp=" << unstamped << '\n';
  return 0;
}
