# rm_utils 
通用工具包

## 如何使用该库？

1. 在package.xml中添加依赖项
```
<depend>rm_utils</depend>
```
2. 在include 中添加头文件
```
#include "rm_utils/..."
```

logger模块使用方法:
在需要记录日志的cpp文件中添加头文件
#include "rm_utils/logger/ros_log_wrapper.hpp"


cout重定向使用示例：
rps::cout_redirector.start();  // 开始重定向
std::cout << "这将被记录到日志" << std::endl;
rps::cout_redirector.stop();   // 停止重定向
