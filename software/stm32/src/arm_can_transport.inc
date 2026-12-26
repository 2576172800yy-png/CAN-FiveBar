/* Included by the motor controller after its closed-loop control definitions. */
static uint16_t upload_token, upload_next;
static uint8_t upload_phase; /* 0: no upload, 1: receiving, 2: start accepted */

static void arm_can_init(void)
{
    pin_af(GPIOB, 8, 9);
    pin_af(GPIOB, 9, 9);
    RCC->APB1ENR |= RCC_APB1ENR_CAN1EN;
    CAN1->MCR = CAN_MCR_INRQ | CAN_MCR_NART | CAN_MCR_ABOM;
    while (!(CAN1->MSR & CAN_MSR_INAK)) {}
    CAN1->BTR = arm.sysclk == 168000000u ? 0x00180006u : 0x00050003u;
    CAN1->FMR |= CAN_FMR_FINIT;
    CAN1->FA1R = 0u;
    CAN1->FS1R = 1u;
    CAN1->FM1R = 0u;
    CAN1->FFA1R = 0u;
    /* Match 0x110..0x117, data and standard frames only. */
    CAN1->sFilterRegister[0].FR1 = (uint32_t)ARM_HEARTBEAT << 21;
    CAN1->sFilterRegister[0].FR2 = (0x7F8u << 21) | CAN_RI0R_IDE | CAN_RI0R_RTR;
    CAN1->FA1R = 1u;
    CAN1->FMR &= ~CAN_FMR_FINIT;
    CAN1->MCR &= ~CAN_MCR_INRQ;
}

static void arm_can_send(unsigned mailbox, uint32_t id, const uint8_t *data)
{
    if ((CAN1->TSR & (CAN_TSR_TME0 << mailbox)) == 0u)
        return;
    CAN1->sTxMailBox[mailbox].TDTR = 8u;
    CAN1->sTxMailBox[mailbox].TDLR = arm_u32(data);
    CAN1->sTxMailBox[mailbox].TDHR = arm_u32(data + 4);
    CAN1->sTxMailBox[mailbox].TIR = (id << 21) | CAN_TI0R_TXRQ;
}

static void arm_can_status(void)
{
    uint8_t data[8];
    if (elapsed_ms % 50u != 0u || arm.heartbeat == 0u ||
        elapsed_ms - heartbeat_ms >= LEASE_MS)
        return;
    arm_put32(data, (uint32_t)arm.encoder_a);
    arm_put32(data + 4, (uint32_t)arm.encoder_b);
    arm_can_send(1u, ARM_ENCODERS, data);
    arm_put32(data, elapsed_ms);
    arm_put16(data + 4, (uint16_t)arm.index);
    data[6] = (uint8_t)arm.state;
    data[7] = ARM_CAN_REV;
    arm_can_send(2u, ARM_STATUS, data);
}

static void arm_can_poll(void)
{
    if ((CAN1->RF0R & CAN_RF0R_FMP0) == 0u)
        return;
    uint32_t id = CAN1->sFIFOMailBox[0].RIR;
    uint32_t len = CAN1->sFIFOMailBox[0].RDTR & 15u;
    uint8_t data[8];
    arm_put32(data, CAN1->sFIFOMailBox[0].RDLR);
    arm_put32(data + 4, CAN1->sFIFOMailBox[0].RDHR);
    CAN1->RF0R = CAN_RF0R_RFOM0;
    if (id & (CAN_RI0R_IDE | CAN_RI0R_RTR))
        return;
    id >>= 21;
    if (id == ARM_STOP && len == 0u) {
        upload_phase = 0u;
        arm.command = 0u;
        stop(IDLE);
        return;
    }
    if (id == ARM_HEARTBEAT && len == 1u && data[0] == ARM_CAN_REV) {
        if (elapsed_ms - heartbeat_ms >= LEASE_MS)
            upload_phase = 0u;
        if (++arm.heartbeat == 0u)
            ++arm.heartbeat;
        /* Refresh immediately so a second frame in this PWM period sees it. */
        heartbeat_value = arm.heartbeat;
        heartbeat_ms = elapsed_ms;
        return;
    }
    if (arm.heartbeat == 0u || elapsed_ms - heartbeat_ms >= LEASE_MS)
        return;

    uint16_t token = arm_u16(data);
    uint8_t result = 1u;
    if (id == ARM_BEGIN && len == 6u) {
        uint16_t count = arm_u16(data + 2);
        uint16_t step = arm_u16(data + 4);
        if (token != 0u && arm.state != RUNNING && arm.state != SETTLING &&
            count >= 2u && count <= PATH_CAPACITY && step >= 20u && step <= 100u) {
            if (upload_phase == 1u && upload_token == token) {
                result = (uint8_t)(arm.count != count || arm.step_ms != step);
            } else {
                upload_token = token;
                upload_next = 0u;
                upload_phase = 1u;
                arm.count = count;
                arm.step_ms = step;
                result = 0u;
            }
        }
    } else if (id == ARM_POINT && len == 8u) {
        uint16_t index = arm_u16(data + 2);
        int32_t a = (int16_t)arm_u16(data + 4), b = (int16_t)arm_u16(data + 6);
        if (token == upload_token && upload_phase == 1u && index < arm.count &&
            in_range(a, POSITION_LIMIT) && in_range(b, POSITION_LIMIT)) {
            if (index < upload_next) {
                result = (uint8_t)(path[index].a != a || path[index].b != b);
            } else if (index == upload_next) {
                path[index] = (point_t){a, b};
                ++upload_next;
                result = 0u;
            }
        }
    } else if (id == ARM_START && len == 2u) {
        if (token == upload_token && upload_phase == 2u)
            result = 0u; /* Retry an ACK without restarting the trajectory. */
        else if (token == upload_token && upload_phase == 1u && upload_next == arm.count) {
            if (path_is_valid()) {
                upload_phase = 2u;
                arm.command = CMD_START;
                result = 0u;
            }
        }
    } else {
        return;
    }
    arm_put16(data, token);
    data[2] = (uint8_t)(id - ARM_HEARTBEAT);
    data[3] = result;
    arm_put16(data + 4, upload_next);
    data[6] = data[7] = 0u;
    arm_can_send(0u, ARM_ACK, data);
}
