/**
 * @file referee_UI.cpp
 * @brief RoboMaster 裁判系统客户端自定义 UI 图形/字符构帧与发送实现
 */
#include "referee_UI.hpp"
#include "crc_ref.hpp"

#include <cstdarg>
#include <cstdio>
#include <cstring>

namespace mod {

/**
 * @brief 按裁判系统协议将最多 3 字符的图形名逆序写入 graphic_name 字段
 */
void RefereeUi::assignGraphName(uint8_t dst[3], const char src[3]) noexcept {
    dst[0] = 0;
    dst[1] = 0;
    dst[2] = 0;
    if (src == nullptr) {
        return;
    }
    for (int i = 0; i < 3 && src[i] != '\0'; ++i) {
        dst[2 - i] = static_cast<uint8_t>(src[i]);
    }
}

/**
 * @brief 填充直线图形描述结构体
 */
void RefereeUi::drawLine(GraphData &graph, const char name[3], UiGraphOperate operate, uint32_t layer,
                         UiGraphColor color, uint32_t width, uint32_t start_x, uint32_t start_y,
                         uint32_t end_x, uint32_t end_y) noexcept {
    assignGraphName(graph.graphic_name, name);
    graph.operate_type = static_cast<uint32_t>(operate);
    graph.graphic_type = static_cast<uint32_t>(UiGraphType::Line);
    graph.layer        = layer;
    graph.color        = static_cast<uint32_t>(color);
    graph.start_angle  = 0;
    graph.end_angle    = 0;
    graph.width        = width;
    graph.start_x      = start_x;
    graph.start_y      = start_y;
    graph.radius       = 0;
    graph.end_x        = end_x;
    graph.end_y        = end_y;
}

/**
 * @brief 填充矩形图形描述结构体
 */
void RefereeUi::drawRectangle(GraphData &graph, const char name[3], UiGraphOperate operate, uint32_t layer,
                              UiGraphColor color, uint32_t width, uint32_t start_x, uint32_t start_y,
                              uint32_t end_x, uint32_t end_y) noexcept {
    assignGraphName(graph.graphic_name, name);
    graph.graphic_type = static_cast<uint32_t>(UiGraphType::Rectangle);
    graph.operate_type = static_cast<uint32_t>(operate);
    graph.layer        = layer;
    graph.color        = static_cast<uint32_t>(color);
    graph.start_angle  = 0;
    graph.end_angle    = 0;
    graph.width        = width;
    graph.start_x      = start_x;
    graph.start_y      = start_y;
    graph.radius       = 0;
    graph.end_x        = end_x;
    graph.end_y        = end_y;
}

/**
 * @brief 填充圆形图形描述结构体
 */
void RefereeUi::drawCircle(GraphData &graph, const char name[3], UiGraphOperate operate, uint32_t layer,
                           UiGraphColor color, uint32_t width, uint32_t start_x, uint32_t start_y,
                           uint32_t radius) noexcept {
    assignGraphName(graph.graphic_name, name);
    graph.graphic_type = static_cast<uint32_t>(UiGraphType::Circle);
    graph.operate_type = static_cast<uint32_t>(operate);
    graph.layer        = layer;
    graph.color        = static_cast<uint32_t>(color);
    graph.start_angle  = 0;
    graph.end_angle    = 0;
    graph.width        = width;
    graph.start_x      = start_x;
    graph.start_y      = start_y;
    graph.radius       = radius;
    graph.end_x        = 0;
    graph.end_y        = 0;
}

/**
 * @brief 填充椭圆图形描述结构体（end_x/end_y 对应 X/Y 半轴长度）
 */
void RefereeUi::drawOval(GraphData &graph, const char name[3], UiGraphOperate operate, uint32_t layer,
                         UiGraphColor color, uint32_t width, uint32_t start_x, uint32_t start_y,
                         uint32_t end_x, uint32_t end_y) noexcept {
    assignGraphName(graph.graphic_name, name);
    graph.graphic_type = static_cast<uint32_t>(UiGraphType::Ellipse);
    graph.operate_type = static_cast<uint32_t>(operate);
    graph.layer        = layer;
    graph.color        = static_cast<uint32_t>(color);
    graph.start_angle  = 0;
    graph.end_angle    = 0;
    graph.width        = width;
    graph.start_x      = start_x;
    graph.start_y      = start_y;
    graph.radius       = 0;
    graph.end_x        = end_x;
    graph.end_y        = end_y;
}

/**
 * @brief 填充圆弧图形描述结构体
 */
void RefereeUi::drawArc(GraphData &graph, const char name[3], UiGraphOperate operate, uint32_t layer,
                        UiGraphColor color, uint32_t start_angle, uint32_t end_angle, uint32_t width,
                        uint32_t start_x, uint32_t start_y, uint32_t end_x, uint32_t end_y) noexcept {
    assignGraphName(graph.graphic_name, name);
    graph.graphic_type = static_cast<uint32_t>(UiGraphType::Arc);
    graph.operate_type = static_cast<uint32_t>(operate);
    graph.layer        = layer;
    graph.color        = static_cast<uint32_t>(color);
    graph.start_angle  = start_angle;
    graph.end_angle    = end_angle;
    graph.width        = width;
    graph.start_x      = start_x;
    graph.start_y      = start_y;
    graph.radius       = 0;
    graph.end_x        = end_x;
    graph.end_y        = end_y;
}

/**
 * @brief 填充浮点数显示图形结构体（scaled_value 为实际值乘以 1000 后的 32 位有符号整数）
 */
void RefereeUi::drawFloat(GraphData &graph, const char name[3], UiGraphOperate operate, uint32_t layer,
                          UiGraphColor color, uint32_t size, uint32_t digit, uint32_t width,
                          uint32_t start_x, uint32_t start_y, int32_t scaled_value) noexcept {
    assignGraphName(graph.graphic_name, name);
    graph.graphic_type = static_cast<uint32_t>(UiGraphType::Float);
    graph.operate_type = static_cast<uint32_t>(operate);
    graph.layer        = layer;
    graph.color        = static_cast<uint32_t>(color);
    graph.width        = width;
    graph.start_x      = start_x;
    graph.start_y      = start_y;
    graph.start_angle  = size;
    graph.end_angle    = digit;
    // 协议将 32 位定点数拆分打包进 radius(10b) / end_x(11b) / end_y(11b) 位域
    graph.radius       = static_cast<uint32_t>(scaled_value) & 0x3FFu;
    graph.end_x        = (static_cast<uint32_t>(scaled_value) >> 10) & 0x7FFu;
    graph.end_y        = (static_cast<uint32_t>(scaled_value) >> 21) & 0x7FFu;
}

/**
 * @brief 填充整数显示图形结构体
 */
void RefereeUi::drawInt(GraphData &graph, const char name[3], UiGraphOperate operate, uint32_t layer,
                        UiGraphColor color, uint32_t size, uint32_t width, uint32_t start_x,
                        uint32_t start_y, int32_t value) noexcept {
    assignGraphName(graph.graphic_name, name);
    graph.graphic_type = static_cast<uint32_t>(UiGraphType::Int);
    graph.operate_type = static_cast<uint32_t>(operate);
    graph.layer        = layer;
    graph.color        = static_cast<uint32_t>(color);
    graph.start_angle  = size;
    graph.end_angle    = 0;
    graph.width        = width;
    graph.start_x      = start_x;
    graph.start_y      = start_y;
    // 将 32 位整数拆分打包进 radius(10b) / end_x(11b) / end_y(11b) 位域
    graph.radius       = static_cast<uint32_t>(value) & 0x3FFu;
    graph.end_x        = (static_cast<uint32_t>(value) >> 10) & 0x7FFu;
    graph.end_y        = (static_cast<uint32_t>(value) >> 21) & 0x7FFu;
}

/**
 * @brief 填充格式化字符串 UI 结构体（最多 30 字节字符载荷）
 */
void RefereeUi::drawChar(StringData &graph, const char name[3], UiGraphOperate operate, uint32_t layer,
                         UiGraphColor color, uint32_t size, uint32_t width, uint32_t start_x,
                         uint32_t start_y, const char *fmt, ...) noexcept {
    assignGraphName(graph.graph_control.graphic_name, name);
    graph.graph_control.graphic_type = static_cast<uint32_t>(UiGraphType::Char);
    graph.graph_control.operate_type = static_cast<uint32_t>(operate);
    graph.graph_control.layer        = layer;
    graph.graph_control.color        = static_cast<uint32_t>(color);
    graph.graph_control.width        = width;
    graph.graph_control.start_x      = start_x;
    graph.graph_control.start_y      = start_y;
    graph.graph_control.start_angle  = size;
    graph.graph_control.radius       = 0;
    graph.graph_control.end_x        = 0;
    graph.graph_control.end_y        = 0;

    std::memset(graph.show_data, 0, sizeof(graph.show_data));
    if (fmt != nullptr) {
        va_list ap;
        va_start(ap, fmt);
        std::vsnprintf(reinterpret_cast<char *>(graph.show_data), sizeof(graph.show_data), fmt, ap);
        va_end(ap);
    }
    // 字符型 UI 使用 end_angle 字段表示实际字符串长度
    graph.graph_control.end_angle = static_cast<uint32_t>(
        std::strlen(reinterpret_cast<const char *>(graph.show_data)));
}

/**
 * @brief 组帧并发送删除指定图层或全部图层的 UI 交互指令
 */
void RefereeUi::deleteLayer(const RefereeId &id, UiDeleteOperate operate, uint8_t layer) {
    if (referee_ == nullptr) {
        return;
    }

    constexpr uint16_t kHeaderLen = static_cast<uint16_t>(JudgeFrameLength::Header);
    constexpr uint16_t kCmdIdLen  = static_cast<uint16_t>(JudgeFrameLength::CmdId);
    constexpr uint16_t kTailLen   = static_cast<uint16_t>(JudgeFrameLength::Tail);
    constexpr uint16_t kCrc8Len   = static_cast<uint16_t>(JudgeFrameLength::Crc8);
    constexpr uint16_t kDataLen =
        static_cast<uint16_t>(InteractiveDataLength::Head) + static_cast<uint16_t>(InteractiveDataLength::UiDel);

    // 构造裁判系统学生交互帧：[5B 帧头+CRC8][2B CmdID][6B 子内容头][载荷][2B CRC16]
    UiDeleteFrame frame{};
    frame.frame_header.sof         = kRefereeSof;
    frame.frame_header.data_length = kDataLen;
    frame.frame_header.seq         = seq_;
    frame.frame_header.crc8        = RefereeCrc::getCrc8(reinterpret_cast<const uint8_t *>(&frame), kCrc8Len);

    frame.cmd_id                = static_cast<uint16_t>(RefereeCmdId::StudentInteractive);
    frame.data_head.data_cmd_id = static_cast<uint16_t>(InteractiveDataId::UiDel);
    frame.data_head.receiver_id = id.client_id;
    frame.data_head.sender_id   = id.robot_id;

    frame.delete_operate = static_cast<uint8_t>(operate);
    frame.layer          = layer;

    frame.frame_tail = RefereeCrc::getCrc16(
        reinterpret_cast<const uint8_t *>(&frame),
        static_cast<uint32_t>(kHeaderLen + kCmdIdLen + kDataLen));

    referee_->send(reinterpret_cast<const uint8_t *>(&frame),
                   static_cast<uint16_t>(kHeaderLen + kCmdIdLen + kDataLen + kTailLen));
    ++seq_;
}

/**
 * @brief 批量打包并发送 1/2/5/7 个图形对象至操作手客户端
 */
void RefereeUi::refreshGraphs(const RefereeId &id, const GraphData *graphs, std::size_t count) {
    if (referee_ == nullptr || graphs == nullptr) {
        return;
    }

    // 裁判系统协议仅支持单包 1、2、5、7 个图形的子内容 ID
    InteractiveDataId draw_id{};
    switch (count) {
    case 1:
        draw_id = InteractiveDataId::UiDraw1;
        break;
    case 2:
        draw_id = InteractiveDataId::UiDraw2;
        break;
    case 5:
        draw_id = InteractiveDataId::UiDraw5;
        break;
    case 7:
        draw_id = InteractiveDataId::UiDraw7;
        break;
    default:
        return;
    }

    constexpr uint16_t kHeaderLen  = static_cast<uint16_t>(JudgeFrameLength::Header);
    constexpr uint16_t kCmdIdLen   = static_cast<uint16_t>(JudgeFrameLength::CmdId);
    constexpr uint16_t kTailLen    = static_cast<uint16_t>(JudgeFrameLength::Tail);
    constexpr uint16_t kCrc8Len    = static_cast<uint16_t>(JudgeFrameLength::Crc8);
    constexpr uint16_t kHeadLen    = static_cast<uint16_t>(InteractiveDataLength::Head);
    constexpr uint16_t kPerDrawLen = static_cast<uint16_t>(InteractiveDataLength::UiPerDraw);

    const uint16_t data_len  = static_cast<uint16_t>(kHeadLen + count * kPerDrawLen);
    const uint16_t total_len = static_cast<uint16_t>(kHeaderLen + kCmdIdLen + data_len + kTailLen);

    UiGraphRefreshHeader header{};
    header.frame_header.sof         = kRefereeSof;
    header.frame_header.data_length = data_len;
    header.frame_header.seq         = seq_;
    header.frame_header.crc8        = RefereeCrc::getCrc8(reinterpret_cast<const uint8_t *>(&header), kCrc8Len);
    header.cmd_id                   = static_cast<uint16_t>(RefereeCmdId::StudentInteractive);
    header.data_head.data_cmd_id    = static_cast<uint16_t>(draw_id);
    header.data_head.receiver_id    = id.client_id;
    header.data_head.sender_id      = id.robot_id;

    // 拼接帧前缀与各个图形数据块，并在帧尾追加整帧 CRC16
    constexpr uint16_t kPrefixLen = static_cast<uint16_t>(kHeaderLen + kCmdIdLen + kHeadLen);
    std::memcpy(tx_buffer_.data(), &header, kPrefixLen);

    for (std::size_t i = 0; i < count; ++i) {
        std::memcpy(tx_buffer_.data() + kPrefixLen + i * kPerDrawLen, &graphs[i], kPerDrawLen);
    }

    RefereeCrc::appendCrc16(tx_buffer_.data(), total_len);
    referee_->send(tx_buffer_.data(), total_len);
    ++seq_;
}

/**
 * @brief 打包并发送单个字符串图形对象至操作手客户端
 */
void RefereeUi::refreshChar(const RefereeId &id, const StringData &string_data) {
    if (referee_ == nullptr) {
        return;
    }

    constexpr uint16_t kHeaderLen = static_cast<uint16_t>(JudgeFrameLength::Header);
    constexpr uint16_t kCmdIdLen  = static_cast<uint16_t>(JudgeFrameLength::CmdId);
    constexpr uint16_t kTailLen   = static_cast<uint16_t>(JudgeFrameLength::Tail);
    constexpr uint16_t kCrc8Len   = static_cast<uint16_t>(JudgeFrameLength::Crc8);
    constexpr uint16_t kDataLen =
        static_cast<uint16_t>(InteractiveDataLength::Head) + static_cast<uint16_t>(InteractiveDataLength::UiDrawChar);

    UiCharRefreshFrame frame{};
    frame.frame_header.sof         = kRefereeSof;
    frame.frame_header.data_length = kDataLen;
    frame.frame_header.seq         = seq_;
    frame.frame_header.crc8        = RefereeCrc::getCrc8(reinterpret_cast<const uint8_t *>(&frame), kCrc8Len);

    frame.cmd_id                = static_cast<uint16_t>(RefereeCmdId::StudentInteractive);
    frame.data_head.data_cmd_id = static_cast<uint16_t>(InteractiveDataId::UiDrawChar);
    frame.data_head.receiver_id = id.client_id;
    frame.data_head.sender_id   = id.robot_id;

    frame.string_data = string_data;

    frame.frame_tail = RefereeCrc::getCrc16(
        reinterpret_cast<const uint8_t *>(&frame),
        static_cast<uint32_t>(kHeaderLen + kCmdIdLen + kDataLen));

    referee_->send(reinterpret_cast<const uint8_t *>(&frame),
                   static_cast<uint16_t>(kHeaderLen + kCmdIdLen + kDataLen + kTailLen));
    ++seq_;
}

} // namespace mod
