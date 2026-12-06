#pragma once

#include "referee_protocol.hpp"
#include "rm_referee.hpp"

#include <array>
#include <cstddef>
#include <cstdint>

namespace mod {

#pragma pack(1)
struct UiDeleteFrame {
    FrameHeader              frame_header;
    uint16_t                 cmd_id;
    StudentInteractiveHeader data_head;
    uint8_t                  delete_operate;
    uint8_t                  layer;
    uint16_t                 frame_tail;
};

struct UiGraphRefreshHeader {
    FrameHeader              frame_header;
    uint16_t                 cmd_id;
    StudentInteractiveHeader data_head;
    uint16_t                 frame_tail;
};

struct UiCharRefreshFrame {
    FrameHeader              frame_header;
    uint16_t                 cmd_id;
    StudentInteractiveHeader data_head;
    StringData               string_data;
    uint16_t                 frame_tail;
};
#pragma pack()

/**
 * @brief RoboMaster client UI drawing builder and packet transmitter.
 *
 * Eliminates global UI_Seq state by encapsulating packet sequence number and
 * bound Referee transport inside each RefereeUi instance.
 */
class RefereeUi {
public:
    explicit RefereeUi(Referee *referee = nullptr) noexcept : referee_(referee) {}

    void bind(Referee &referee) noexcept { referee_ = &referee; }
    [[nodiscard]] uint8_t seq() const noexcept { return seq_; }

    /* ---- Pure graphic builders ---- */

    static void drawLine(GraphData &graph, const char name[3], UiGraphOperate operate, uint32_t layer,
                         UiGraphColor color, uint32_t width, uint32_t start_x, uint32_t start_y,
                         uint32_t end_x, uint32_t end_y) noexcept;

    static void drawRectangle(GraphData &graph, const char name[3], UiGraphOperate operate, uint32_t layer,
                              UiGraphColor color, uint32_t width, uint32_t start_x, uint32_t start_y,
                              uint32_t end_x, uint32_t end_y) noexcept;

    static void drawCircle(GraphData &graph, const char name[3], UiGraphOperate operate, uint32_t layer,
                           UiGraphColor color, uint32_t width, uint32_t start_x, uint32_t start_y,
                           uint32_t radius) noexcept;

    static void drawOval(GraphData &graph, const char name[3], UiGraphOperate operate, uint32_t layer,
                         UiGraphColor color, uint32_t width, uint32_t start_x, uint32_t start_y,
                         uint32_t end_x, uint32_t end_y) noexcept;

    static void drawArc(GraphData &graph, const char name[3], UiGraphOperate operate, uint32_t layer,
                        UiGraphColor color, uint32_t start_angle, uint32_t end_angle, uint32_t width,
                        uint32_t start_x, uint32_t start_y, uint32_t end_x, uint32_t end_y) noexcept;

    static void drawFloat(GraphData &graph, const char name[3], UiGraphOperate operate, uint32_t layer,
                          UiGraphColor color, uint32_t size, uint32_t digit, uint32_t width,
                          uint32_t start_x, uint32_t start_y, int32_t scaled_value) noexcept;

    static void drawInt(GraphData &graph, const char name[3], UiGraphOperate operate, uint32_t layer,
                        UiGraphColor color, uint32_t size, uint32_t width, uint32_t start_x,
                        uint32_t start_y, int32_t value) noexcept;

    static void drawChar(StringData &graph, const char name[3], UiGraphOperate operate, uint32_t layer,
                         UiGraphColor color, uint32_t size, uint32_t width, uint32_t start_x,
                         uint32_t start_y, const char *fmt, ...) noexcept;

    /* ---- Packet transmitters ---- */

    void deleteLayer(const RefereeId &id, UiDeleteOperate operate, uint8_t layer);

    /**
     * @brief Push 1, 2, 5, or 7 GraphData elements in a single referee UI frame.
     */
    void refreshGraphs(const RefereeId &id, const GraphData *graphs, std::size_t count);

    template <typename... Graphs>
    void refreshGraphs(const RefereeId &id, const Graphs &...graphs) {
        static_assert(sizeof...(Graphs) == 1 || sizeof...(Graphs) == 2 ||
                          sizeof...(Graphs) == 5 || sizeof...(Graphs) == 7,
                      "Referee protocol only supports refreshing 1, 2, 5, or 7 graphs");
        const std::array<GraphData, sizeof...(Graphs)> arr = {graphs...};
        refreshGraphs(id, arr.data(), arr.size());
    }

    void refreshChar(const RefereeId &id, const StringData &string_data);

private:
    static void assignGraphName(uint8_t dst[3], const char src[3]) noexcept;

    Referee *referee_ = nullptr;
    uint8_t  seq_     = 0;
    std::array<uint8_t, 512> tx_buffer_{};
};

} // namespace mod
