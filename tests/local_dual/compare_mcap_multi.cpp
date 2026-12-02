#include <mcap/reader.hpp>
#include <cassert>
#include <cstring>
#include <map>
#include <string>
#include <vector>
#include <iostream>
struct Row { uint64_t log,pub; std::vector<std::byte> bytes; };
auto read(const char* p) { mcap::McapReader r; assert(r.open(p).ok());std::map<std::string,Row> result; for(const auto& x:r.readMessages()) result[x.channel->topic]={x.message.logTime,x.message.publishTime,{x.message.data,x.message.data+x.message.dataSize}};return result; }
int main(int argc,char** argv) {assert(argc==3);auto a=read(argv[1]),b=read(argv[2]);assert(a.size()==8&&b.size()==8);for(int i=0;i<8;i++){auto k="/sample"+std::to_string(i);auto x=a.at(k),y=b.at(k);assert(x.log==y.log&&x.bytes==y.bytes);if(i<6) assert(y.pub==1700000000123456789ULL);else assert(y.pub==x.pub);}std::cout<<"8 ROS topics preserved; 6 capture timestamps corrected; TF and event times preserved\n";}
