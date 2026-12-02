# ROS RVL codec

The files `include/compressed_depth_image_transport/rvl_codec.hpp` and
`src/rvl_codec.cpp` are unmodified from `ros-perception/image_transport_plugins`
at commit `a7b9b85111b9e394d707f43973179a720d92a86c`. Their respective license
notices are retained in the files. `src/archive_rvl.cpp` is the local C ABI
adapter. The depth image wrapper must preserve all input uint16 values; it must
not use the upstream depth-max filter, which can replace large values with zero.
