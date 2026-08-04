#include "field_navigation.h"
#include "action_localization.h"
#include "rcs.h"

typedef struct
{
    uint8_t node_a;
    uint8_t node_b;
} Field_Edge;

/* 正式场地图坐标确认后，只修改这一张节点表 */
const Field_Node field_nodes[FIELD_NODE_COUNT] =
{
    { 200.0f,  200.0f, 0.0f},
    {1200.0f,  200.0f, 0.0f},
    {2200.0f,  200.0f, 0.0f},
    { 200.0f, 1200.0f, 0.0f},
    {1200.0f, 1200.0f, 0.0f},
    {2200.0f, 1200.0f, 0.0f},
    { 200.0f, 2200.0f, 0.0f},
    {1200.0f, 2200.0f, 0.0f},
    {2200.0f, 2200.0f, 0.0f}
};

static const Field_Edge field_edges[FIELD_EDGE_COUNT] =
{
    {FIELD_NODE_0, FIELD_NODE_1},
    {FIELD_NODE_1, FIELD_NODE_2},
    {FIELD_NODE_3, FIELD_NODE_4},
    {FIELD_NODE_4, FIELD_NODE_5},
    {FIELD_NODE_6, FIELD_NODE_7},
    {FIELD_NODE_7, FIELD_NODE_8},
    {FIELD_NODE_0, FIELD_NODE_3},
    {FIELD_NODE_3, FIELD_NODE_6},
    {FIELD_NODE_1, FIELD_NODE_4},
    {FIELD_NODE_4, FIELD_NODE_7},
    {FIELD_NODE_2, FIELD_NODE_5},
    {FIELD_NODE_5, FIELD_NODE_8}
};

volatile uint8_t field_blocked_edges[FIELD_EDGE_COUNT];
volatile Field_Navigation_Debug field_navigation_debug;

/* 可在Keil Watch中调整导航平移和旋转速度。 */
float field_move_speed = ACTION_MOVE_SPEED_DEFAULT;
float field_rotate_speed = ACTION_ROTATE_SPEED_DEFAULT;

static uint8_t Field_Navigation_Find_Path(uint8_t start_node, uint8_t target_node);

//@name: Field_Navigation_Init
//@brief: 设置车辆当前所在节点，清空障碍和旧路线
uint8_t Field_Navigation_Init(uint8_t start_node)
{
    uint8_t index;

    if (start_node >= FIELD_NODE_COUNT) {
        return 0;
    }

    field_navigation_debug = (Field_Navigation_Debug){0};
    field_navigation_debug.current_node = start_node;
    field_navigation_debug.target_node  = start_node;
    field_navigation_debug.next_node    = start_node;
    field_navigation_debug.status       = FIELD_NAVIGATION_IDLE;

    for (index = 0; index < FIELD_EDGE_COUNT; index++) {
        field_blocked_edges[index] = 0;
    }
    return 1;
}

//@name: Field_Navigation_Set_Obstacle
//@brief: 比赛开始前设置某条道路是否有障碍，blocked填1表示禁止通行
//@note: 导航运行期间不允许修改障碍，避免路线执行到一半发生突变
uint8_t Field_Navigation_Set_Obstacle(uint8_t edge, uint8_t blocked)
{
    if ((edge >= FIELD_EDGE_COUNT) ||
        (field_navigation_debug.status == FIELD_NAVIGATION_RUNNING)) {
        return 0;
    }

    field_blocked_edges[edge] = blocked == 0 ? 0 : 1;
    return 1;
}

//@name: Field_Navigation_Goto
//@brief: 从当前已到达节点规划到目标节点的无障碍路线
uint8_t Field_Navigation_Goto(uint8_t target_node)
{
    if ((target_node >= FIELD_NODE_COUNT) ||
        (field_navigation_debug.status == FIELD_NAVIGATION_RUNNING)) {
        return 0;
    }

    field_navigation_debug.target_node = target_node;
    if (Field_Navigation_Find_Path(field_navigation_debug.current_node, target_node) == 0) {
        field_navigation_debug.status = FIELD_NAVIGATION_NO_PATH;
        BaseMove_P2P(0.0f, 0.0f, 0.0f);
        return 0;
    }

    if (field_navigation_debug.route_length <= 1) {
        field_navigation_debug.status = FIELD_NAVIGATION_FINISHED;
        BaseMove_P2P(0.0f, 0.0f, 0.0f);
        return 1;
    }

    field_navigation_debug.route_index = 1;
    field_navigation_debug.next_node   = field_navigation_debug.route[1];
    field_navigation_debug.status      = FIELD_NAVIGATION_RUNNING;
    return 1;
}

//@name: Field_Navigation_Update
//@brief: 非阻塞执行当前路线，到达一个节点后自动切换到下一个节点
void Field_Navigation_Update(void)
{
    uint8_t next_node;

    if (field_navigation_debug.status != FIELD_NAVIGATION_RUNNING) {
        return;
    }

    next_node = field_navigation_debug.route[field_navigation_debug.route_index];
    field_navigation_debug.next_node = next_node;

    if (Action_Localization_P2P(field_nodes[next_node].x,
                                field_nodes[next_node].y,
                                field_nodes[next_node].yaw,
                                field_move_speed,
                                field_rotate_speed) == 0) {
        return;
    }

    field_navigation_debug.current_node = next_node;
    field_navigation_debug.route_index++;
    if (field_navigation_debug.route_index >= field_navigation_debug.route_length) {
        field_navigation_debug.status = FIELD_NAVIGATION_FINISHED;
        BaseMove_P2P(0.0f, 0.0f, 0.0f);
    } else {
        field_navigation_debug.next_node =
            field_navigation_debug.route[field_navigation_debug.route_index];
    }
}

//@name: Field_Navigation_Stop
//@brief: 立即停止底盘并取消尚未完成的路线
void Field_Navigation_Stop(void)
{
    BaseMove_P2P(0.0f, 0.0f, 0.0f);
    field_navigation_debug.route_length = 0;
    field_navigation_debug.route_index  = 0;
    field_navigation_debug.target_node  = field_navigation_debug.current_node;
    field_navigation_debug.next_node    = field_navigation_debug.current_node;
    field_navigation_debug.status       = FIELD_NAVIGATION_IDLE;
}

static uint8_t Field_Navigation_Find_Path(uint8_t start_node, uint8_t target_node)
{
    uint8_t queue[FIELD_NODE_COUNT];
    uint8_t previous[FIELD_NODE_COUNT];
    uint8_t visited[FIELD_NODE_COUNT] = {0};
    uint8_t reverse_route[FIELD_ROUTE_MAX];
    uint8_t queue_head = 0;
    uint8_t queue_tail = 0;
    uint8_t reverse_length = 0;
    uint8_t current_node;
    uint8_t neighbour;
    uint8_t edge;
    uint8_t index;

    for (index = 0; index < FIELD_NODE_COUNT; index++) {
        previous[index] = 0xFFU;
    }

    queue[queue_tail++] = start_node;
    visited[start_node] = 1;

    while (queue_head < queue_tail) {
        current_node = queue[queue_head++];
        if (current_node == target_node) {
            break;
        }

        for (edge = 0; edge < FIELD_EDGE_COUNT; edge++) {
            if (field_blocked_edges[edge] != 0) {
                continue;
            }

            if (field_edges[edge].node_a == current_node) {
                neighbour = field_edges[edge].node_b;
            } else if (field_edges[edge].node_b == current_node) {
                neighbour = field_edges[edge].node_a;
            } else {
                continue;
            }

            if (visited[neighbour] == 0) {
                visited[neighbour]  = 1;
                previous[neighbour] = current_node;
                queue[queue_tail++] = neighbour;
            }
        }
    }

    if (visited[target_node] == 0) {
        field_navigation_debug.route_length = 0;
        return 0;
    }

    current_node = target_node;
    while (1) {
        reverse_route[reverse_length++] = current_node;
        if (current_node == start_node) {
            break;
        }
        current_node = previous[current_node];
    }

    field_navigation_debug.route_length = reverse_length;
    for (index = 0; index < reverse_length; index++) {
        field_navigation_debug.route[index] = reverse_route[reverse_length - 1 - index];
    }
    return 1;
}

/*
赛前使用示例：
1. Field_Navigation_Init(FIELD_NODE_0)。
2. 若道路1-2和4-5有障碍，调用Set_Obstacle(FIELD_EDGE_1_2,1)和Set_Obstacle(FIELD_EDGE_4_5,1)。
3. Action参考点设置完成后调用Field_Navigation_Goto(FIELD_NODE_8)。
4. ChassisTask持续调用Field_Navigation_Update，route数组可在Keil Watch中直接查看。
*/
