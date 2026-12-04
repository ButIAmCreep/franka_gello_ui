#define main mcap_retime_main
#include "/work/ops/diagnostics/local_dual/mcap_retime.cpp"
#undef main
#include <cassert>
int main() {
  mcap::Message m{}; uint64_t value=0;
  std::byte le[]={std::byte{0},std::byte{1},std::byte{0},std::byte{0},std::byte{1},std::byte{0},std::byte{0},std::byte{0},std::byte{2},std::byte{0},std::byte{0},std::byte{0}};
  m.data=le;m.dataSize=sizeof(le);assert(stamp(m,value)&&value==1000000002ULL);
  std::byte be[]={std::byte{0},std::byte{0},std::byte{0},std::byte{0},std::byte{0},std::byte{0},std::byte{0},std::byte{1},std::byte{0},std::byte{0},std::byte{0},std::byte{2}};
  m.data=be;assert(stamp(m,value)&&value==1000000002ULL);
  m.dataSize=8;assert(!stamp(m,value));m.dataSize=12;
  be[7]=std::byte{0};assert(!stamp(m,value));be[7]=std::byte{1};
  be[8]=std::byte{0xff};assert(!stamp(m,value));
  assert(has_leading_stamp("sensor_msgs/msg/JointState"));
  assert(has_leading_stamp("foxglove_msgs/msg/CompressedVideo"));
  assert(!has_leading_stamp("tf2_msgs/msg/TFMessage"));
}
