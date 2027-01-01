#ifndef SIM_PROTO_H
#define SIM_PROTO_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define SIM_PROTO_VERSION       1U
#define SIM_PROTO_MAX_LINE      512U
#define SIM_PROTO_MAX_UART_LINE 128U
#define SIM_PROTO_MAX_JOINTS    4U
#define SIM_PROTO_MAX_ACTUATORS 4U

typedef enum {
    SIM_PROTO_MODE_IDLE   = 0,
    SIM_PROTO_MODE_POS    = 1,
    SIM_PROTO_MODE_VEL    = 2,
    SIM_PROTO_MODE_EFFORT = 3
} SimProto_MotorMode_t;

typedef struct {
    uint8_t id;
    float   pos;
    float   vel;
    float   eff;
} SimProto_JointFb_t;

typedef struct {
    uint8_t              id;
    SimProto_MotorMode_t mode;
    float                target;
    float                eff_lim;
} SimProto_ActuatorCmd_t;

typedef struct {
    uint32_t           ticks;
    bool               has_in_mask;
    uint32_t           in_mask;
    uint8_t            joint_count;
    SimProto_JointFb_t joints[SIM_PROTO_MAX_JOINTS];
} SimProto_StepIn_t;

typedef struct {
    uint32_t               t_ms;
    bool                   has_out_mask;
    uint32_t               out_mask;
    uint8_t                cmd_count;
    SimProto_ActuatorCmd_t cmds[SIM_PROTO_MAX_ACTUATORS];
} SimProto_StepOut_t;

typedef enum {
    SIM_PROTO_CMD_HELLO = 0,
    SIM_PROTO_CMD_STEP,
    SIM_PROTO_CMD_RESET,
    SIM_PROTO_CMD_UART_LINE
} SimProto_CmdOp_t;

typedef struct {
    SimProto_CmdOp_t  op;
    uint32_t          version;
    SimProto_StepIn_t step;
    char              uart_line[SIM_PROTO_MAX_UART_LINE];
} SimProto_Cmd_t;

/** @brief Decode a single NUL-terminated line (without trailing '\n').
 *  Returns false on malformed syntax or out-of-range fields. 
 */
bool SimProto_DecodeCmd(const char* line, SimProto_Cmd_t* out);

// Encode responses (always newline-terminated and NUL-terminated). */
bool SimProto_EncodeAck(const SimProto_StepOut_t* out, char* buf, size_t cap, size_t* out_len);
bool SimProto_EncodeOk(char* buf, size_t cap, size_t* out_len);
bool SimProto_EncodeOkVersion(uint32_t version, char* buf, size_t cap, size_t* out_len);
bool SimProto_EncodeErr(const char* reason, char* buf, size_t cap, size_t* out_len);

#endif /* SIM_PROTO_H */