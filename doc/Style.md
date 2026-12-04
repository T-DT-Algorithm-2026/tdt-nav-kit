# 代码与文档风格规范

## 适用范围

本文约定 C++、CMake、目录树和 Markdown 的写法。目录布局、依赖选择、部署方式、公开接口和数值行为由各项目的设计与构建约定决定，不由风格示例决定。

正例展示推荐写法，反例突出具体问题，不表示其中每一行都错。示例沿用原有的工程名称、路径、类型和依赖，以保留问题发生的上下文。示例中的文件、构建选项和接口不代表当前项目已提供，也不是要求照搬的模板。

## 文件和目录

目录层级应反映实际职责。新增文件沿用所在目录的命名方式；没有既定写法时，复合文件名用 `camelCase`，取能说明职责的短名。对应的 C++ 头文件和实现文件使用同名的 `.hpp` 和 `.cpp`；项目把两者放在同一模块时，不额外创建一套镜像目录。测试文件名应能看出被测对象，例如 `linearTest.cpp`。不为统一外观重命名现有入口，也不提前搭建没有实际职责的目录或空框架。

正例：在 `timestral` 的线性算子场景中，入口和模块职责一目了然。这是局部目录示意，不是完整文件清单。

~~~text
timestral/
├── timestral.hpp               # 公开入口
└── reference/
    ├── linear.hpp              # 线性计算
    └── linear.cpp
~~~

反例：在同一场景中，为一对文件额外维护镜像层级，并增加没有实际用途的抽象目录。公开头文件与实现分离有真实用途时，不属于这一反例。

~~~text
timestral/
├── include/reference/linear.hpp
├── src/reference/linear.cpp
└── framework/factory/manager/base/
~~~

## 文本和空行

- 文本文件使用 UTF-8 无 BOM，去掉行尾空白，非空文件以一个换行结束。换行符遵循仓库已有约定，避免格式修改引入整文件换行差异。
- C++ 和 CMake 的层级缩进用四个空格，不用 Tab。顶层定义之间留一个空行；函数内只在处理阶段变化时留一个空行，不连续插入多个空行。
- 注释紧贴所说明的声明或语句，标题、段落、列表和代码围栏用空行分隔。
- 不为对齐而给变量名、赋值号或普通参数补空格。成组字段的短行尾注释可在组内对齐；复杂约束放在声明前。构造函数初始化列表按其专门的续行规则对齐。
- 长行按参数或表达式边界换行，优先保留可读的语义分组，不为凑固定列宽切碎声明。

正例：

~~~cpp
float sum = 0.0f;
float scale = 1.0f; // 最小有效缩放

for (float value : values) {
    sum += value;
}
~~~

反例：给普通局部变量补空格作对齐、连续留空行，并压缩整个循环体。

~~~cpp
float sum   = 0.0f;
float scale = 1.0f;                         // 最小有效缩放


for (float value : values) { sum += value; }
~~~

## 文件头和包含顺序

头文件用简短的块注释，通过 `@file` 和 `@brief` 交代文件及职责。不要写生成时间、修改历史、装饰图或没有依据的作者署名。真实的许可和版权声明按适用要求保留，不能为排版删掉。

`#pragma once` 放在文件头之后，与上下各隔一个空行。实现文件先包含对应的自身头文件，再依次列标准库、第三方库和其他项目头文件。组间留一个空行，组内按路径字典序排列；标准库和第三方库用尖括号，项目头文件用双引号。直接包含实际用到的声明，不依赖其他头文件恰好间接引入，也不引入该文件不需要的依赖。

头文件正例：

~~~cpp
/***************
 * @file config.hpp
 * @brief 模型配置及维度校验。
 ***************/

#pragma once

#include <cstddef>
#include <string>

#include "tensor.hpp"
~~~

实现文件正例：

~~~cpp
#include "config.hpp"

#include <limits>
#include <stdexcept>

#include "tensor.hpp"
~~~

反例：没有实际信息的署名，没有沿用上文约定的头文件形式，引入用不到的依赖和非标准聚合头，并用 `using namespace` 污染使用者的命名空间。问题不在于使用 Eigen，而在于该配置头文件不需要它。

~~~cpp
// Created by AI. High-performance universal config manager.
#ifndef CONFIG_HPP
#define CONFIG_HPP
#include <Eigen/Dense>
#include <bits/stdc++.h>
using namespace std;
#endif
~~~

## 命名和声明

- 类型和枚举值用 `PascalCase`，例如 `ModelConfig`、`ScalarType`、`Float32`。函数、局部变量、参数、成员和 `constexpr` 常量用 `camelCase`，例如 `loadWeights`、`patchSize`、`minimumScale`。不额外添加 `m_`、尾部下划线或匈牙利前缀。
- 命名空间用简短的小写词，内容不额外缩进，结束处可写简短的命名空间注释。不要在头文件中写 `using namespace`。
- 需要宏时，用大写加下划线；可能进入公共作用域的宏加项目前缀。普通常量、类型或函数优先用对应的语言构件表达。
- 外部协议、序列化字段和配置键保留原名。将外部数据映射到 C++ 成员时，再应用 C++ 的命名约定。
- 一条声明只定义一个变量，标量在声明时初始化。用 `nullptr` 表示空指针。初始化表达式已清楚表明类型时可用 `auto`；精度或类型转换影响理解时，写出类型。

正例：区分 C++ 命名风格和外部字段名。

~~~cpp
enum class ScalarType {
    Float32,
    Float16
};

std::size_t patchSize = 32;
std::size_t headCount = 4;
float minimumScale = 1e-6f;
const std::string configKey = "block_schedule";
~~~

反例：命名混杂，一条声明包含多个变量，还为统一外观改了外部字段。

~~~cpp
#define MIN_SCALE 1e-6
struct model_config {};
int patch_size = 32, n = 4;
float m_minimumScale_ = MIN_SCALE;
const std::string configKey = "blockSchedule";
~~~

循环下标 `i`、`j`、`k` 以及公式里约定俗成的 `q`、`k`、`v` 可以用短名；跨作用域使用的名字应能传达实际含义。

## 花括号、空格和控制流

类、结构体、函数、命名空间、控制块和 lambda 的左花括号与声明同行，前面留一个空格。`public:`、`private:` 等访问标记与 `class` 同级，成员缩进四个空格。类定义以 `};` 结束。

控制关键字后留一个空格，普通函数名和左括号之间不留空格。括号内侧不加空格，逗号后加一个空格。二元运算符两侧留空格；成员访问、作用域限定、下标及一元运算符内部不插空格。范围 `for` 的冒号两侧留一个空格。

单条语句的 `if`、`else` 和循环也用花括号。不要把整个函数体或控制块压成一行；仅需默认行为的特殊成员函数用 `= default` 表达。`else` 和 `catch` 紧接上一个右花括号。

正例：

~~~cpp
class ModelConfig {
public:
    ModelConfig() = default;

    bool isValid() const;

private:
    std::size_t patchSize = 32;
};

if (headCount == 0) {
    return false;
} else {
    return modelDim % headCount == 0;
}

for (std::size_t i = 0; i < values.size(); ++i) {
    values[i] *= scale;
}
~~~

反例：

~~~cpp
class ModelConfig
{
    public:
        bool isValid ()const{return true;}
};

if(headCount==0) return false;
else{return modelDim%headCount==0;}
~~~

指针和引用符号贴类型，基础类型的 `const` 写在类型前。同一处不混用多种间距。

正例：

~~~cpp
const Tensor& input = context;
Tensor* output = nullptr;
~~~

反例：

~~~cpp
Tensor const &input = context;
Tensor * output = NULL;
~~~

## 参数、初始化和表达式换行

简短的声明和调用保持一行。需要换行时，左括号留在首行，每个参数单独一行并缩进四个空格，右括号另起一行，和首行对齐。声明的 `const`、分号或函数定义的左花括号跟在右括号后。声明和调用采用同一种续行方式，不跟着首个参数的位置悬挂对齐。

正例：

~~~cpp
bool hasShape(const Tensor& input, const Shape& shape);

void linear(
    const Tensor& input,
    const Tensor& weight,
    Tensor& output
);

linear(
    context,
    projectionWeight,
    projectionOutput
);
~~~

反例：

~~~cpp
void linear(const Tensor& input,
            const Tensor& weight,
            Tensor& output);

linear(context,
       projectionWeight, projectionOutput);
~~~

较长的构造函数初始化列表每项一行。冒号行缩进四个空格，后续项与第一项的成员名对齐，逗号放在上一项末尾。这是普通参数不作列对齐的特例。表达式续行时把运算符放在下一行开头，不因排版改变计算分组或累加顺序。

正例：两个片段分别展示初始化列表和条件换行，并不要求所有构造函数或条件都拆行。

~~~cpp
TensorView::TensorView(float* data, std::size_t size)
    : data(data),
      elementCount(size) {
}

const bool valid = patchSize > 0
    && headCount > 0
    && modelDim % headCount == 0;
~~~

构造参数与成员同名时，可在初始化列表里直接映射。普通赋值使用不同参数名，或用 `this->` 标明成员，避免 `value = value`。

## 注释和接口说明

注释说明职责、约束或原因，不逐句翻译代码，不写营销词、生成过程或装饰横幅。普通行注释用 `// `；需要提取为接口文档时，可用 `/// ` 和确有必要的标签，不为每个小函数套模板。短字段注释用短语，需说明多个条件时用完整句子。

公开接口只写调用方需要知道的内容，例如输入形状、单位、内存布局、所有权、缺失值和错误条件。使用 `@param` 时，参数名必须与声明一致。行尾注释用于短字段说明，复杂约束放在声明前。

正例：前一段交代调用约束，后一段解释为什么不能随意改累加精度。

~~~cpp
/// @brief 检查连续行主序输入的维度。
/// @param input 输入形状为(B,V,T)，NaN表示缺失值；检查期间不修改数据。
/// @return 维度非零且存储大小匹配时返回true。
bool hasValidShape(const Tensor& input);

// 使用FP64累加因果统计，减少长上下文中方差计算的消减误差。
double sum = 0.0;
~~~

反例：标签和参数对不上，文字也没有说明真正的输入边界或精度理由。

~~~cpp
/**
 * @brief This powerful function performs validation.
 * @param x input
 * @return result
 */
bool hasValidShape(const Tensor& input);

// 定义一个double类型的变量sum并初始化为0。
double sum = 0.0;
~~~

算法实现若依赖上游公式或特定版本，注明对应来源，并解释容易误改的地方。以下是值得保留的注释主题示例：RoPE 的分量布局、SwiGLU 的计算顺序、掩码含义、累加精度和缓存失效条件。不保留大段注释掉的旧实现；待办写清问题和下一步。

## 实现可读性与语义保真

- 让资源所有权在类型和作用域中清楚可见。能由标准容器或 RAII 对象管理的资源，不把释放责任分摊给多个分支。非拥有访问需要说清有效期。
- 错误信息应给出定位问题所需的上下文，例如文件、字段或输入名称。不要用看似成功的默认值掩盖失败。
- 精度、舍入和累加类型影响结果时，应明确表达。只做格式修改时，不重排浮点计算，不改变错误行为或公开接口。

正例：分配和释放由同一个对象负责。

~~~cpp
std::vector<float> values(elementCount, 0.0f);
~~~

反例：释放依赖后续分支，异常路径的所有权不明确。

~~~cpp
float* values = new float[elementCount];
// 后续分支负责释放，异常路径以后再处理。
~~~

## CMake

使用小写命令。多行调用的参数缩进四个空格，结束括号单独成行。源文件归属应能从目标定义直接读出；优先显式列出实现文件，不使用宽泛的 `GLOB` 隐式收集。只声明已有实际用途的目标。注释解释不明显的设置理由，不复述命令字面含义。

编译标准、包含路径、选项和链接依赖优先在目标级设置，按实际传播范围使用 `PUBLIC`、`PRIVATE` 或 `INTERFACE`。不要为单个目标覆盖全局编译标志或硬编码构建类型。依赖若是可选的，写清它的启用条件和作用范围；具体依赖及默认开关值由项目决定。

正例：`timestral` 和 Eigen 示例展示如何把源文件、编译特性和条件依赖放在相应目标上。示例保留原有的 `PUBLIC` 写法；如果某项编译特性只供实现文件使用，应改为 `PRIVATE`。示例里的 C++ 版本、依赖和开关值均不构成通用要求。

~~~cmake
add_library(timestral
    timestral/reference/linear.cpp
)

# linear.cpp并行算子依赖cpp17的execution
target_compile_features(timestral PUBLIC cxx_std_17)

target_include_directories(timestral PUBLIC
    "${CMAKE_CURRENT_SOURCE_DIR}"
)

option(TIMESTRAL_USE_EIGEN "启用Eigen后端" OFF)

if(TIMESTRAL_USE_EIGEN)
    find_package(Eigen3 REQUIRED)
    target_link_libraries(timestral PRIVATE Eigen3::Eigen)
endif()
~~~

反例：强制覆盖构建类型和全局编译标志，隐式收集源文件，并把本例的可选依赖变成硬依赖。本机指令集和 `-ffast-math` 还可能改变可移植性或数值行为，不属于风格调整。

~~~cmake
SET(CMAKE_BUILD_TYPE Release)
set(CMAKE_CXX_FLAGS "-O3 -march=native -ffast-math")
include_directories(./)
file(GLOB SOURCES "timestral/*/*.cpp")
find_package(Eigen3 REQUIRED)
~~~

## Markdown、目录树和文风

- 中文段落简短，直接说明用途、依赖、用法和限制。不把一句话拆成多行口号，不用加粗标签代替标题，不用装饰性分隔线或无证据的性能描述。
- 一个文档用一个 `#` 标题，正文从 `##` 开始，按层级递进。并列事项用无序列表，有先后次序才用编号，需要逐项比较才用表格。普通说明不套引用块。
- 正文源码一段一行，不为固定列宽拆开长链接。一个列表项讲清一件事，需要展开时用子列表。
- 代码围栏注明语言，例如 `cpp`、`cmake`、`text`、`markdown`、`bash` 或 `powershell`。同一文档统一用同一种围栏标记；嵌套展示 Markdown 时可加长外层围栏。在围栏外说明示例是否省略了前置步骤，避免把示意当作可直接运行的命令。
- 写状态或更新说明时，区分已实现、计划中和已知限制；不编造版本号、发布日期、运行命令、输出或性能数字。

正例：分开描述现状和接下来的工作。

~~~~markdown
## 当前状态

目前仅完成目录和规划，尚未实现模型加载和预测。

## 下一步

1. 固定模型版本和权重校验值。
2. 整理配置字段及权重形状。
~~~~

反例：标题层级跳跃，装饰多于信息，且把未经验证的能力写成事实。

~~~~markdown
### 🚀 极致性能，开箱即用！

**核心能力：**
> 全面支持所有模型与后端。

---

## 未来路线图总结

我们将持续赋能高效推理。
~~~~

目录树用 `text` 围栏，使用 `├──`、`└──` 和 `│`，每级占四个等宽字符的位置。只列理解结构所需的层次，短注释仅在同一棵树内对齐。计划中的文件要标明状态，不混入现有清单。

正例：

~~~text
.agents/
├── memory/                     # 持久规划和进度
└── temp/                       # 本地临时文件
~~~

反例：混用了竖线字符，缩进不一致，注释没有解释目录用途。

~~~text
.agents/
|   ├── memory/ # 核心记忆管理体系
| └── temp/                         # 全能工作空间
~~~

中英文混排以易读和一致为准，例如“使用 C++17 实现推理”。同一术语在同一文档中使用统一拼写。技术名称直接写在正文里；标识符、表达式和配置值用行内代码。

链接用说明目标内容的文字。引用仓库内真实文件时使用相对路径，目标可用尖括号包住，不写本机绝对路径，也不链接到尚未创建的文件。引用会变化的外部源码时，尽量固定版本，需要精确定位时附行号。

正例：以下是原目录下的相对链接写法，仅展示 Markdown 源码，不是本文的实际跳转。

~~~markdown
入口说明放在[项目说明](<../../README.md>)，细节放在[设计约定](<design.md>)。
~~~

反例：把本机绝对路径当成使用说明、给不存在的示例添加运行入口，或在多处复制整段规划代替指向原文。

## 表达与沟通

写文档、写注释或和用户沟通时，用清楚、友好的话。能用常用词说清，就不用黑话；必要的技术术语可以保留，读者不熟悉就解释一句。不要堆一串抽象说法或铺垫来绕开问题。

先回答用户问的。要的是正文或具体改动，就直接给出来。没做、没验证或还不确定，就照实说。下面两个例子用来对照语气和写法，不是固定的回复模板。

反例：

~~~text
你说我的龙味太重。这个反馈我接住了，但这里需要先做一次语义层面的解耦：龙味重，不等价于回答质量低；回答质量低，也不能反向坐实龙味的存在。二者可以同时成立，但不能互相充当证据。

我没有否认龙味，也没有试图通过否认自己没有否认龙味来规避对龙味的承认。这里需要锁住的是事实口径，而不是情绪口径。

真正的问题已经浮出来了：此前的非龙语约束只落在了提示词层，没有下沉到表达执行面，导致约束虽然被模型吃进去了，却没有真正形成硬门控。

这次我把非龙语治理协议重新压实：

- **输入侧：** 建立用户意图的单一真值源，不擅自扩写需求。
- **生成侧：** 引入黑话抑制门控与负向语义护栏。
- **输出侧：** 通过龙味哨兵拦截未经授权的抽象表达。
- **验收侧：** 建立可回归、可追溯、可证伪的非龙语交付契约。

这里不是再套一层协议来解决协议过多的问题，而是通过最小协议约束非必要协议的生成。协议本身是否属于非必要协议，需要交给协议层的必要性门控判断，而不是在协议外拍脑门。

我已经把「不将用户要求写入交付物」作为交付契约写入交付物，并将「禁止额外门控」落盘为不可绕过的硬门控。这两处不做隐式兜底，也不靠模型自觉。

但需要明确：门控存在，不代表门控生效；门控生效，不代表门控覆盖完整；门控覆盖完整，也不能证明不存在门控之外的龙语泄漏路径。

因此，目前只能将状态收敛到 `NON_DRAGON_READY`，不能直接标记为 `NON_DRAGON_VERIFIED`。前者是能力就绪态，后者是真实用户验收态。这两个状态必须拆开，不能为了制造完成感而强行合并。

我没有跑真实的非龙语生成测试，也没有虚构测试通过的证据。当前唯一能够坐实的是，非龙语生成所依赖的前置约束已经具备进入验证面的条件。至于验证面是否具备承接这些条件的能力，目前证据链还没有闭环。

下一刀最值钱的不是继续补协议，而是把协议到执行面的最后一公里打穿，用真实的非龙语正文把这个闭环跑实。

本轮先不生成正文，避免在验收口径尚未拉齐的情况下引入新的语义漂移。

**一句话收口：**

真正的去龙化，不是在龙语上面再包一层去龙化协议，而是让去龙化协议本身也进入去龙化门控，直到整个去龙化链路不再依赖龙语来证明自己已经去龙化。

这次方向已经对齐，但不虚假标绿。

未修改文件。
~~~

正例：

~~~text
说得对，之前确实写得太绕了，黑话一堆。后面我改掉这毛病，不瞎加戏也不堆术语，写完自己先读顺了再发出来。
对应的文件我已经改好了，下面是按新风格直接写的第一版：
[这里直接放写好的正文 / 具体改动内容]
你先看这一版顺不顺眼，哪块还别扭直接跟我说，我接着改。
~~~

## 自检清单

- [ ] 文档、注释和回复读起来清楚友好，没有用黑话绕弯；回复直接回答了用户问的事。
- [ ] 文件名、目录层级和模块职责清楚，没有为形式增加空框架或重复结构。
- [ ] 缩进、空白、文件末尾换行和现有换行约定一致。
- [ ] 头文件格式、包含顺序、命名、指针与引用间距一致。
- [ ] 花括号、控制流、参数续行和表达式分组易读，没有为排版改变行为。
- [ ] 注释说明调用约束或实现理由，参数名与声明一致。
- [ ] CMake 设置落在相关目标上，依赖范围清楚，没有误改构建行为。
- [ ] Markdown 层级、围栏、目录树、术语和链接一致，状态和数据有依据。

若采用自动格式化工具，用正例验证配置；注释是否准确、示例是否误导、排版是否改变求值语义，仍需审查。
