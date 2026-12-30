#include "W5500.h"
#include "cmsis_os2.h"
#include <string.h>

//BSB 块 + W5500 常用寄存器/命令
enum
{
    W5500_COMMON = 0x00U, W5500_S0 = 0x08U, W5500_TX = 0x10U, W5500_RX = 0x18U,
    W5500_MR = 0x00U, W5500_SUBR = 0x05U, W5500_SHAR = 0x09U, W5500_SIPR = 0x0FU,
    W5500_PHY = 0x2EU, W5500_VERSION = 0x39U,
    W5500_SN_MR = 0x00U, W5500_SN_CR = 0x01U, W5500_SN_IR = 0x02U, W5500_SN_SR = 0x03U,
    W5500_SN_PORT = 0x04U, W5500_SN_DIPR = 0x0CU, W5500_SN_DPORT = 0x10U,
    W5500_SN_RXBUF = 0x1EU, W5500_SN_TXBUF = 0x1FU,
    W5500_SN_TX_FSR = 0x20U, W5500_SN_TX_WR = 0x24U,
    W5500_SN_RX_RSR = 0x26U, W5500_SN_RX_RD = 0x28U,
    W5500_OPEN = 0x01U, W5500_CLOSE = 0x10U, W5500_SEND = 0x20U, W5500_RECV = 0x40U,
    W5500_UDP_MODE = 0x02U, W5500_UDP_READY = 0x22U
};

static uint8_t w5500_mac[6] = {0x02U, 0x08U, 0xDCU, 0x12U, 0x34U, 0x56U};
static uint8_t w5500_ip[4] = {192U, 168U, 7U, 100U};
static uint8_t w5500_mask[4] = {255U, 255U, 255U, 0U};
static uint8_t w5500_peer[4] = {192U, 168U, 7U, 10U};
static uint8_t w5500_port[2] = {0x13U, 0x88U};

W5500 w5500;
uint8_t w5500_buf[8U + 64U];//UDP 头 + 一帧，0x03 是 38 字节

//一次片选搬 3 字节 SPI 头 + 数据，VDM 控制字 = 块 | 写位
static void W5500_Transfer(W5500 *w, uint8_t block, uint16_t addr, uint8_t *buf, uint16_t len, uint8_t write)
{
    uint8_t tx[3U + W5500_TX_MAX];
    uint8_t rx[3U + W5500_TX_MAX];

    tx[0] = (uint8_t)(addr >> 8);
    tx[1] = (uint8_t)addr;
    tx[2] = (uint8_t)(block | (write ? 0x04U : 0x00U));
    if (write)
        memcpy(&tx[3], buf, len);

    HAL_GPIO_WritePin(w->cs_port, w->cs_pin, GPIO_PIN_RESET);
    if (HAL_SPI_TransmitReceive(w->hspi, tx, rx, (uint16_t)(len + 3U), 10U) == HAL_OK)
    {
        if (!write)
            memcpy(buf, &rx[3], len);
    }
    else
    {
        w->error = 1U;
    }
    HAL_GPIO_WritePin(w->cs_port, w->cs_pin, GPIO_PIN_SET);
}

static uint8_t W5500_ReadByte(W5500 *w, uint8_t block, uint16_t addr)
{
    uint8_t value = 0U;

    W5500_Transfer(w, block, addr, &value, 1U, 0U);
    return value;
}

static void W5500_WriteByte(W5500 *w, uint8_t block, uint16_t addr, uint8_t value)
{
    W5500_Transfer(w, block, addr, &value, 1U, 1U);
}

static uint16_t W5500_Read16(W5500 *w, uint8_t block, uint16_t addr)
{
    uint8_t value[2];

    W5500_Transfer(w, block, addr, value, 2U, 0U);
    return (uint16_t)(((uint16_t)value[0] << 8) | value[1]);
}

static void W5500_Write16(W5500 *w, uint8_t block, uint16_t addr, uint16_t value)
{
    uint8_t data[2] = {(uint8_t)(value >> 8), (uint8_t)value};

    W5500_Transfer(w, block, addr, data, 2U, 1U);
}

static uint32_t W5500_Read32(const uint8_t *data)
{
    return ((uint32_t)data[0] << 24) | ((uint32_t)data[1] << 16) |
           ((uint32_t)data[2] << 8) | data[3];
}

static uint64_t W5500_Read64(const uint8_t *data)
{
    return ((uint64_t)W5500_Read32(data) << 32) | W5500_Read32(data + 4U);
}

//帧尾 CRC-32/ISO-HDLC，和 zlib.crc32 同值
static uint32_t W5500_Crc32(const uint8_t *data, uint16_t len)
{
    uint32_t crc = 0xFFFFFFFFU;

    for (uint16_t i = 0U; i < len; i++)
    {
        crc ^= data[i];
        for (uint8_t bit = 0U; bit < 8U; bit++)
            crc = (crc & 1U) ? ((crc >> 1) ^ 0xEDB88320U) : (crc >> 1);
    }
    return crc ^ 0xFFFFFFFFU;
}

//UDP socket 0，端口 5000
static void W5500_Open(W5500 *w)
{
    W5500_WriteByte(w, W5500_S0, W5500_SN_CR, W5500_CLOSE);
    W5500_WriteByte(w, W5500_S0, W5500_SN_IR, 0x1FU);
    W5500_WriteByte(w, W5500_S0, W5500_SN_MR, W5500_UDP_MODE);
    W5500_Transfer(w, W5500_S0, W5500_SN_PORT, w5500_port, 2U, 1U);
    W5500_WriteByte(w, W5500_S0, W5500_SN_CR, W5500_OPEN);
}

//位姿帧：54 52 01 type seq len payload crc32，大端
static void W5500_Frame(W5500 *w, const uint8_t *f, uint16_t len)
{
    uint16_t plen;

    if (len < 14U || f[0] != 0x54U || f[1] != 0x52U || f[2] != 0x01U)
    {
        w->drop++;
        return;
    }

    plen = (uint16_t)(((uint16_t)f[8] << 8) | f[9]);
    if (plen != (uint16_t)(len - 14U))
    {
        w->drop++;
        return;
    }

    if (W5500_Crc32(f, (uint16_t)(len - 4U)) != W5500_Read32(&f[len - 4U]))
    {
        w->drop++;
        return;
    }

    w->frames++;
    w->last_ms = HAL_GetTick();
    w->online = 1U;

    if (f[3] == 0x01U)//链路测试，只算在线
    {
        if (plen != 0U)
            w->drop++;
        return;
    }
    if (f[3] != 0x03U)//0x02 关节反馈暂不处理
        return;
    if (plen != 24U)
    {
        w->drop++;
        return;
    }

    w->seq = W5500_Read32(&f[4]);
    w->pose_us = W5500_Read64(&f[10]);
    w->x_mm = (int32_t)W5500_Read32(&f[18]);
    w->y_mm = (int32_t)W5500_Read32(&f[22]);
    w->z_mm = (int32_t)W5500_Read32(&f[26]);
    w->yaw_urad = (int32_t)W5500_Read32(&f[30]);
    w->pose_ms = HAL_GetTick();
    w->valid = 1U;
}

static void W5500_HardReset(void)
{
    HAL_GPIO_WritePin(W5500_RST_GPIO_Port, W5500_RST_Pin, GPIO_PIN_RESET);
    osDelay(10);
    HAL_GPIO_WritePin(W5500_RST_GPIO_Port, W5500_RST_Pin, GPIO_PIN_SET);
    osDelay(50);//等 W5500 起来
}

uint8_t W5500_Init(W5500 *w, SPI_HandleTypeDef *hspi, GPIO_TypeDef *cs_port, uint16_t cs_pin)
{
    uint8_t value;

    w->hspi = hspi;
    w->cs_port = cs_port;
    w->cs_pin = cs_pin;
    w->error = 0U;
    w->online = 0U;
    w->valid = 0U;                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                         
    w->peer_port = 0U;
    w->frames = 0U;
    w->drop = 0U;
    w->tx_frames = 0U;
    w->tx_drop = 0U;
    w->last_ms = HAL_GetTick();
    w->pose_ms = w->last_ms;

    HAL_GPIO_WritePin(cs_port, cs_pin, GPIO_PIN_SET);

    W5500_HardReset();//先硬复位，MCU 复位后 W5500 也跟着回到干净状态

    //0x04 确认模块在，再软复位
    w->version = W5500_ReadByte(w, W5500_COMMON, W5500_VERSION);
    if (w->version != 0x04U)
        return 0U;

    value = 0x80U;
    W5500_Transfer(w, W5500_COMMON, W5500_MR, &value, 1U, 1U);
    osDelay(2U);

    if (W5500_ReadByte(w, W5500_COMMON, W5500_VERSION) != 0x04U)
        return 0U;

    W5500_Transfer(w, W5500_COMMON, W5500_SUBR, w5500_mask, 4U, 1U);
    W5500_Transfer(w, W5500_COMMON, W5500_SHAR, w5500_mac, 6U, 1U);
    W5500_Transfer(w, W5500_COMMON, W5500_SIPR, w5500_ip, 4U, 1U);
    W5500_WriteByte(w, W5500_S0, W5500_SN_RXBUF, 2U);
    W5500_WriteByte(w, W5500_S0, W5500_SN_TXBUF, 2U);
    W5500_Open(w);

    return !w->error;
}

uint8_t W5500_Poll(W5500 *w)
{
    uint8_t state;
    uint16_t queued;
    uint16_t rd;
    uint16_t len;

    w->error = 0U;
    if ((uint32_t)(HAL_GetTick() - w->last_ms) > 200U)//200ms 没合法帧就掉线
        w->online = 0U;
    if ((uint32_t)(HAL_GetTick() - w->pose_ms) > 200U)
        w->valid = 0U;

    w->phy = W5500_ReadByte(w, W5500_COMMON, W5500_PHY);
    if ((w->phy & 1U) == 0U)
        return !w->error;

    state = W5500_ReadByte(w, W5500_S0, W5500_SN_SR);
    if (state != W5500_UDP_READY)
    {
        W5500_Open(w);
        return !w->error;
    }

    queued = W5500_Read16(w, W5500_S0, W5500_SN_RX_RSR);
    if (queued < 8U)
        return !w->error;

    rd = W5500_Read16(w, W5500_S0, W5500_SN_RX_RD);
    W5500_Transfer(w, W5500_RX, rd, w5500_buf, 8U, 0U);//UDP 头：源 IP、源端口、载荷长度
    len = (uint16_t)(((uint16_t)w5500_buf[6] << 8) | w5500_buf[7]);

    if (len > 2048U - 8U)//超过 socket 缓冲，重开
    {
        w->error = 1U;
        return 0U;
    }
    if (queued < (uint16_t)(8U + len))//这包还没收全，下轮再读
        return !w->error;

    if (len <= 64U)
        W5500_Transfer(w, W5500_RX, (uint16_t)(rd + 8U), &w5500_buf[8], len, 0U);

    //每轮只收一包，不管认不认识都推进读指针
    W5500_Write16(w, W5500_S0, W5500_SN_RX_RD, (uint16_t)(rd + 8U + len));
    W5500_WriteByte(w, W5500_S0, W5500_SN_CR, W5500_RECV);

    if (len > 64U || memcmp(w5500_buf, w5500_peer, 4U) != 0)
    {
        w->drop++;
        return !w->error;
    }

    w->peer_port = (uint16_t)(((uint16_t)w5500_buf[4] << 8) | w5500_buf[5]);
    W5500_Frame(w, &w5500_buf[8], len);
    return !w->error;
}

//快速重试：只重开 socket0，不硬复位 W5500（硬复位要等 PHY 重新协商，慢）
uint8_t W5500_Reopen(W5500 *w)
{
    w->error = 0U;
    W5500_Open(w);
    return !w->error;
}

//UDP 回给电脑：写 socket0 TX 缓冲，更新写指针，再发 SEND
uint8_t W5500_Send(W5500 *w, const uint8_t *buf, uint16_t len)
{
    uint16_t free_size;
    uint16_t tx_wr;
    uint8_t wait;

    if (w->peer_port == 0U || len > W5500_TX_MAX)
        return 0U;

    if (W5500_ReadByte(w, W5500_S0, W5500_SN_SR) != W5500_UDP_READY ||
        W5500_ReadByte(w, W5500_S0, W5500_SN_CR) != 0U)
    {
        w->tx_drop++;
        return 0U;
    }

    free_size = W5500_Read16(w, W5500_S0, W5500_SN_TX_FSR);
    if (free_size < len)
    {
        w->tx_drop++;
        return 0U;
    }

    tx_wr = W5500_Read16(w, W5500_S0, W5500_SN_TX_WR);
    W5500_Transfer(w, W5500_TX, tx_wr, (uint8_t *)buf, len, 1U);
    W5500_Write16(w, W5500_S0, W5500_SN_TX_WR, (uint16_t)(tx_wr + len));

    W5500_Transfer(w, W5500_S0, W5500_SN_DIPR, w5500_peer, 4U, 1U);
    W5500_Write16(w, W5500_S0, W5500_SN_DPORT, w->peer_port);
    W5500_WriteByte(w, W5500_S0, W5500_SN_CR, W5500_SEND);

    for (wait = 0U; wait < 50U; wait++)
    {
        if (W5500_ReadByte(w, W5500_S0, W5500_SN_CR) == 0U)
        {
            w->tx_frames++;
            return 1U;
        }
    }

    w->tx_drop++;
    return 0U;
}
