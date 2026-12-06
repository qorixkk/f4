#pragma once

#include <cstddef>
#include <cstdint>

namespace mod {

/**************************** 协议常量 ****************************/
inline constexpr uint8_t  kRefereeSof         = 0xA5; // 起始字节,协议固定为0xA5
inline constexpr uint8_t  kRobotRed           = 0;
inline constexpr uint8_t  kRobotBlue          = 1;
inline constexpr uint16_t kCommunicateDataLen = 5;    // 自定义交互数据长度
inline constexpr uint16_t kSelfCtrlDataLen    = 30;   // 自定义控制器数据长度
inline constexpr uint16_t kClientDataLen      = 300;  // 自定义客户端数据长度
inline constexpr uint16_t kClientDataRxLen    = 30;   // 自定义客户端接收数据长度

/* 通信协议格式偏移 */
enum class JudgeFrameOffset : uint8_t {
    FrameHeader = 0,
    CmdId       = 5,
    Data        = 7,
};

/* 通信协议长度 */
enum class JudgeFrameLength : uint16_t {
    Header = 5, // 帧头长
    CmdId  = 2, // 命令码长度
    Tail   = 2, // 帧尾CRC16
    Crc8   = 4, // 帧头CRC8校验长度 = 帧头 + 数据长 + 包序号
};

/* 帧头偏移 */
enum class FrameHeaderOffset : uint8_t {
    Sof        = 0, // 起始位
    DataLength = 1, // 帧内数据长度
    Seq        = 3, // 包序号
    Crc8       = 4, // CRC8
};

/* 命令码 ID */
enum class RefereeCmdId : uint16_t {
    GameState               = 0x0001, // 比赛状态数据
    GameResult              = 0x0002, // 比赛结果数据
    GameRobotSurvivors      = 0x0003, // 比赛机器人血量数据
    EventData               = 0x0101, // 场地事件数据
    SupplyProjectileBooking = 0x0103, // 场地补给站预约子弹数据
    RefereeWarning          = 0x0104, // 裁判警告信息
    DartInfo                = 0x0105, // 场地飞镖发射数据
    GameRobotState          = 0x0201, // 机器人状态数据
    PowerHeatData           = 0x0202, // 实时功率热量数据
    GameRobotPos            = 0x0203, // 机器人位置数据
    BuffMusk                = 0x0204, // 机器人增益数据
    RobotHurt               = 0x0206, // 伤害状态数据
    ShootData               = 0x0207, // 实时射击数据
    ProjectileAllowance     = 0x0208, // 弹仓数据
    RfidStatus              = 0x0209, // RFID状态数据
    StudentInteractive      = 0x0301, // 机器人间交互数据
    Custom2Robot            = 0x0302, // 自定义控制器数据
    MapInteractData         = 0x0303, // 小地图交互数据
    RemoteControl           = 0x0304, // 图传链路键鼠数据
    Radar2Server            = 0x0305, // 雷达链路数据
    Custom2Player           = 0x0306, // 自定义控制器向操作端发送数据
    Robot2Custom            = 0x0309, // 机器人向自定义控制器发送数据
    Robot2SelfClient        = 0x0310, // 机器人向自定义客户端发送数据
    SelfClient2Robot        = 0x0311, // 自定义客户端向机器人发送数据
};

/* 命令码数据段长 */
enum class JudgeDataLength : uint16_t {
    GameState           = 11,                        // 0x0001
    GameResult          = 1,                         // 0x0002
    GameRobotHp         = 20,                        // 0x0003, 2026更改为20字节
    EventData           = 4,                         // 0x0101
    RefereeWarning      = 3,                         // 0x0104
    DartInfo            = 3,                         // 0x0105
    GameRobotState      = 17,                        // 0x0201
    PowerHeatData       = 14,                        // 0x0202, 2026更改为14字节
    GameRobotPos        = 16,                        // 0x0203
    BuffMusk            = 8,                         // 0x0204, 2026更改为8字节
    RobotHurt           = 1,                         // 0x0206
    ShootData           = 7,                         // 0x0207
    ProjectileAllowance = 8,                         // 0x0208
    RfidStatus          = 5,                         // 0x0209, 2026更改为5字节
    ReceiveData         = 6 + kCommunicateDataLen,   // 0x0301
    MapInteractData     = 15,                        // 0x0303
    Radar2ServerData    = 48,                        // 0x0305
    SelfCtrl2PlayerData = 8,                         // 0x0306
    /* 图传链路 */
    Custom2RobotData    = 30,                        // 0x0302
    RemoteControlData   = 12,                        // 0x0304
    Robot2CustomData    = 30,                        // 0x0309
    Robot2SelfClient    = 300,                       // 0x0310
    SelfClient2Robot    = 30,                        // 0x0311
};

/* 机器人 ID */
enum class RobotId : uint16_t {
    // 红方机器人 ID
    RHero      = 1,
    REngineer  = 2,
    RStandard1 = 3,
    RStandard2 = 4,
    RStandard3 = 5,
    RAerial    = 6,
    RSentry    = 7,
    RRadar     = 9,
    // 蓝方机器人 ID
    BHero      = 101,
    BEngineer  = 102,
    BStandard1 = 103,
    BStandard2 = 104,
    BStandard3 = 105,
    BAerial    = 106,
    BSentry    = 107,
    BRadar     = 109,
};

/* 交互数据 ID */
enum class InteractiveDataId : uint16_t {
    UiDel           = 0x0100,
    UiDraw1         = 0x0101,
    UiDraw2         = 0x0102,
    UiDraw5         = 0x0103,
    UiDraw7         = 0x0104,
    UiDrawChar      = 0x0110,
    CommunicateData = 0x0200,
};

/* 交互数据长度 */
enum class InteractiveDataLength : uint16_t {
    Head            = 6,
    UiDel           = 2,
    UiPerDraw       = 15,
    UiDrawChar      = 15 + 30,
    RobotCustomData = 30, // 机器人发给自定义控制器数据，长度30
};

/* UI 删除操作 */
enum class UiDeleteOperate : uint8_t {
    NoOperate = 0,
    Layer     = 1,
    All       = 2,
};

/* UI 图形操作 */
enum class UiGraphOperate : uint32_t {
    Add    = 1,
    Change = 2,
    Delete = 3,
};

/* UI 图形类型 */
enum class UiGraphType : uint32_t {
    Line      = 0, // 直线
    Rectangle = 1, // 矩形
    Circle    = 2, // 整圆
    Ellipse   = 3, // 椭圆
    Arc       = 4, // 圆弧
    Float     = 5, // 浮点型
    Int       = 6, // 整型
    Char      = 7, // 字符型
};

/* UI 图形颜色 */
enum class UiGraphColor : uint32_t {
    Main        = 0, // 红蓝主色
    Yellow      = 1,
    Green       = 2,
    Orange      = 3,
    PurplishRed = 4, // 紫红色
    Pink        = 5,
    Cyan        = 6, // 青色
    Black       = 7,
    White       = 8,
};

/**************************** Packed Wire Structs ****************************/
#pragma pack(1)

/* 帧头定义 (5 bytes) */
struct FrameHeader {
    uint8_t  sof         = 0;
    uint16_t data_length = 0;
    uint8_t  seq         = 0;
    uint8_t  crc8        = 0;
};

/* ID: 0x0001  Byte: 11  比赛状态数据 */
struct GameState {
    uint8_t  game_type : 4;
    uint8_t  game_progress : 4;
    uint16_t stage_remain_time;
    uint64_t sync_time_stamp;
};

/* ID: 0x0002  Byte: 1   比赛结果数据 */
struct GameResult {
    uint8_t winner;
};

/* ID: 0x0003  Byte: 20  比赛机器人血量数据 */
struct GameRobotHp {
    uint16_t self_1_robot_hp;
    uint16_t self_2_robot_hp;
    uint16_t self_3_robot_hp;
    uint16_t self_4_robot_hp;
    int16_t  diff_damage;
    uint16_t self_7_robot_hp;
    uint16_t self_outpost_hp;
    uint16_t self_base_hp;
    uint16_t opponent_outpost_hp;
    uint16_t opponent_base_hp;
};

/* ID: 0x0101  Byte: 4   场地事件数据 */
struct EventData {
    uint32_t event_data;
};

/* ID: 0x0104  Byte: 3   裁判警告数据 */
struct RefereeWarning {
    uint8_t level;
    uint8_t offending_robot_id;
    uint8_t count;
};

/* ID: 0x0105  Byte: 3   场地飞镖发射数据 */
struct DartInfo {
    uint8_t  dart_remaining_time;
    uint16_t dart_info;
};

/* ID: 0x0201  Byte: 17  机器人状态数据 */
struct GameRobotState {
    uint8_t  robot_id;
    uint8_t  robot_level;
    uint16_t current_hp;
    uint16_t maximum_hp;
    uint16_t shooter_barrel_cooling_value;
    uint16_t shooter_barrel_heat_limit;
    uint16_t chassis_power_limit;
    float    shooter_speed_limit;
    uint8_t  power_management_gimbal_output : 1;
    uint8_t  power_management_chassis_output : 1;
    uint8_t  power_management_shooter_output : 1;
};

/* ID: 0x0202  Byte: 14  实时功率热量数据 */
struct PowerHeatData {
    uint16_t reserved1;
    uint16_t reserved2;
    uint32_t reserved3;
    uint16_t buffer_energy;
    uint16_t shooter_17mm_barrel_heat;
    uint16_t shooter_42mm_barrel_heat;
};

/* ID: 0x0203  Byte: 16  机器人位置数据 */
struct GameRobotPos {
    float x;
    float y;
    float z;
    float yaw;
};

/* ID: 0x0204  Byte: 8   机器人增益数据 */
struct BuffMusk {
    uint8_t  recovery_buff;
    uint16_t cooling_buff;
    uint8_t  defence_buff;
    uint8_t  vulnerability_buff;
    uint16_t attack_buff;
    uint8_t  remaining_energy;
};

/* ID: 0x0206  Byte: 1   伤害状态数据 */
struct RobotHurt {
    uint8_t armor_id : 4;
    uint8_t hurt_type : 4;
};

/* ID: 0x0207  Byte: 7   实时射击数据 */
struct ShootData {
    uint8_t bullet_type;
    uint8_t shooter_id;
    uint8_t bullet_freq;
    float   bullet_speed;
};

/* ID: 0x0208  Byte: 8   机器人允许发弹量数据 */
struct ProjectileAllowance {
    uint16_t projectile_allowance_17mm;
    uint16_t projectile_allowance_42mm;
    uint16_t remaining_gold_coin;
    uint16_t projectile_allowance_fortress; // 储备17mm弹丸允许发弹量
};

/* ID: 0x0209  Byte: 5   RFID状态数据 */
struct RfidStatus {
    uint32_t rfid_status;
    uint8_t  rfid_status2;
};

/* ID: 0x0303  Byte: 15  选手端小地图交互数据 */
struct MapCommand {
    float    target_position_x;
    float    target_position_y;
    uint8_t  cmd_keyboard;
    uint8_t  target_robot_id;
    uint16_t cmd_source;
    uint8_t  reserved[3]; // 官方文档有矛盾，先这么写保险
};

/* 交互数据头结构 (6 bytes) */
struct StudentInteractiveHeader {
    uint16_t data_cmd_id;
    uint16_t sender_id;
    uint16_t receiver_id;
};

/* 自定义交互数据 */
struct RobotInteractiveData {
    uint8_t data[kCommunicateDataLen];
};

/* 机器人交互信息_发送 */
struct CommunicateSendData {
    FrameHeader              frame_header;
    uint16_t                 cmd_id;
    StudentInteractiveHeader data_head;
    RobotInteractiveData     data;
    uint16_t                 frame_tail;
};

/* 机器人交互信息_接收 */
struct CommunicateReceiveData {
    StudentInteractiveHeader data_head;
    RobotInteractiveData     data;
};

/* UI 图形数据 (15 bytes) */
struct GraphData {
    uint8_t  graphic_name[3];
    uint32_t operate_type : 3;
    uint32_t graphic_type : 3;
    uint32_t layer : 4;
    uint32_t color : 4;
    uint32_t start_angle : 9;
    uint32_t end_angle : 9;
    uint32_t width : 10;
    uint32_t start_x : 11;
    uint32_t start_y : 11;
    uint32_t radius : 10;
    uint32_t end_x : 11;
    uint32_t end_y : 11;
};

/* UI 字符串数据 (45 bytes) */
struct StringData {
    GraphData graph_control;
    uint8_t   show_data[30];
};

/* 图传链路数据 cmd_id: 0x0302 */
struct Custom2RobotData {
    uint8_t data[kSelfCtrlDataLen];
};

/* 图传链路数据 cmd_id: 0x0309 */
struct Robot2CustomData {
    uint8_t data[kSelfCtrlDataLen];
};

/* 图传链路数据 cmd_id: 0x0310 */
struct Robot2ClientData {
    uint8_t data[kClientDataLen];
};

/* 图传链路数据 cmd_id: 0x0311 */
struct Client2RobotData {
    uint8_t data[kClientDataRxLen];
};

#pragma pack()

static_assert(sizeof(FrameHeader) == 5, "FrameHeader wire size mismatch");
static_assert(sizeof(GameState) == 11, "GameState wire size mismatch");
static_assert(sizeof(GameResult) == 1, "GameResult wire size mismatch");
static_assert(sizeof(GameRobotHp) == 20, "GameRobotHp wire size mismatch");
static_assert(sizeof(EventData) == 4, "EventData wire size mismatch");
static_assert(sizeof(RefereeWarning) == 3, "RefereeWarning wire size mismatch");
static_assert(sizeof(DartInfo) == 3, "DartInfo wire size mismatch");
static_assert(sizeof(GameRobotState) == 17, "GameRobotState wire size mismatch");
static_assert(sizeof(PowerHeatData) == 14, "PowerHeatData wire size mismatch");
static_assert(sizeof(GameRobotPos) == 16, "GameRobotPos wire size mismatch");
static_assert(sizeof(BuffMusk) == 8, "BuffMusk wire size mismatch");
static_assert(sizeof(RobotHurt) == 1, "RobotHurt wire size mismatch");
static_assert(sizeof(ShootData) == 7, "ShootData wire size mismatch");
static_assert(sizeof(ProjectileAllowance) == 8, "ProjectileAllowance wire size mismatch");
static_assert(sizeof(RfidStatus) == 5, "RfidStatus wire size mismatch");
static_assert(sizeof(MapCommand) == 15, "MapCommand wire size mismatch");
static_assert(sizeof(StudentInteractiveHeader) == 6, "StudentInteractiveHeader wire size mismatch");
static_assert(sizeof(GraphData) == 15, "GraphData wire size mismatch");
static_assert(sizeof(StringData) == 45, "StringData wire size mismatch");

} // namespace mod
