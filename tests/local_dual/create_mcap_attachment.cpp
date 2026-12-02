#include <mcap/reader.hpp>
#include <mcap/writer.hpp>
#include <string>
#include <iostream>
int main(int argc,char** argv) {
 if(argc!=3) return 2;
 mcap::McapReader r; if(!r.open(argv[1]).ok()) return 3;
 mcap::McapWriter w; mcap::McapWriterOptions opt("ros2"); opt.forceCompression=true;
 if(!w.open(argv[2],opt).ok()) return 4;
 auto i=r.readMessages().begin(); auto v=*i; auto s=*v.schema; w.addSchema(s); auto c=*v.channel; c.schemaId=s.id; w.addChannel(c); auto msg=v.message; msg.channelId=c.id;
 if(!w.write(msg).ok()) return 5;
 std::string bytes="calibration-content-12345"; mcap::Attachment a{}; a.logTime=1700000000000000001ULL; a.createTime=1700000000000000000ULL; a.name="calibration.bin";a.mediaType="application/octet-stream";a.dataSize=bytes.size();a.data=reinterpret_cast<const std::byte*>(bytes.data());
 if(!w.write(a).ok()) return 6;
 mcap::Metadata md; md.name="source"; md.metadata={{"device","synthetic"}}; if(!w.write(md).ok())return 7;
 w.close(); r.close(); return 0;
}
