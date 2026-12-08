# 全场定位解码测试

[test_field_pose.cpp](test_field_pose.cpp) 覆盖分片、有符号字段、航向正负、连续帧、校验和错误、帧尾错误及重连后缓冲清空。

```bash
colcon test --packages-select rcs_location
colcon test-result --verbose
```

[返回上级目录](../README.md)
