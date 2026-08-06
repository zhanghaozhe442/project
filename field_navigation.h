#ifndef FIELD_NAVIGATION_H_
#define FIELD_NAVIGATION_H_

#include <stdint.h>

#define FIELD_NODE_COUNT 9
#define FIELD_EDGE_COUNT 12
#define FIELD_ROUTE_MAX  FIELD_NODE_COUNT

/*
节点编号：
6 ----- 7 ----- 8
|       |       |
3 ----- 4 ----- 5
|       |       |
0 ----- 1 ----- 2
*/
typedef enum
{
    FIELD_NODE_0 = 0,
    FIELD_NODE_1,
    FIELD_NODE_2,
    FIELD_NODE_3,
    FIELD_NODE_4,
    FIELD_NODE_5,
    FIELD_NODE_6,
    FIELD_NODE_7,
    FIELD_NODE_8
} Field_Node_ID;

typedef enum
{
    FIELD_EDGE_0_1 = 0,
    FIELD_EDGE_1_2,
    FIELD_EDGE_3_4,
    FIELD_EDGE_4_5,
    FIELD_EDGE_6_7,
    FIELD_EDGE_7_8,
    FIELD_EDGE_0_3,
    FIELD_EDGE_3_6,
    FIELD_EDGE_1_4,
    FIELD_EDGE_4_7,
    FIELD_EDGE_2_5,
    FIELD_EDGE_5_8
} Field_Edge_ID;

typedef enum
{
    FIELD_NAVIGATION_IDLE = 0,
    FIELD_NAVIGATION_RUNNING,
    FIELD_NAVIGATION_FINISHED,
    FIELD_NAVIGATION_NO_PATH
} Field_Navigation_Status;

typedef struct
{
    float x;
    float y;
    float yaw;
} Field_Node;

typedef struct
{
    uint8_t current_node;
    uint8_t target_node;
    uint8_t next_node;
    uint8_t route[FIELD_ROUTE_MAX];
    uint8_t route_length;
    uint8_t route_index;
    uint8_t status;
} Field_Navigation_Debug;

extern const Field_Node field_nodes[FIELD_NODE_COUNT];
extern volatile uint8_t field_blocked_edges[FIELD_EDGE_COUNT];
extern volatile Field_Navigation_Debug field_navigation_debug;
extern float field_move_speed;
extern float field_rotate_speed;

uint8_t Field_Navigation_Init(uint8_t start_node);
uint8_t Field_Navigation_Set_Obstacle(uint8_t edge, uint8_t blocked);
uint8_t Field_Navigation_Goto(uint8_t target_node);
void Field_Navigation_Update(void);
void Field_Navigation_Stop(void);

#endif
