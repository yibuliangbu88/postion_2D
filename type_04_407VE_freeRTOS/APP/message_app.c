#include "message_app.h"
#include "cmsis_os.h"
#include "can.h"
#include "usart.h"
#include "bsp_can.h"
#include "usbd_cdc_if.h"
#include "IMU_app.h"
#include "dm_imu.h"
#include "bsp_flash.h"

#include <stdio.h>

/* Flash log region used by message module configuration records.
   消息模块配置记录使用的Flash日志区*/
#define MESSAGE_APP_CFG_ADDR_START      (0x0807F000U)
#define MESSAGE_APP_CFG_ADDR_END        (0x08080000U)
/* Flash sector used by config log region on STM32F407VE.
   NOTE: [0x0807F000, 0x0807FFFF] is inside sector 7. */
#define MESSAGE_APP_CFG_FLASH_SECTOR    (FLASH_SECTOR_7)

/* Magic value to validate record ownership/integrity.
   用于识别记录归属和完整的魔术字*/
#define MESSAGE_APP_CFG_MAGIC           (0x4D534750U) /* "MSGP" */

/* Queue length for deferred control requests.
   控制请求的延后理队列长度*/
#define MESSAGE_APP_REQ_QUEUE_LEN       (8U)

/* USB transmit busy retry interval in milliseconds.
   USB发忙状重试间隔，单位*/
#define MESSAGE_APP_USB_TX_RETRY_MS     (2U)

/* cfg_word high 16-bit tag for SEND_TIME records.
   SEND_TIME配置记录在cfg_word第6位使用标*/
#define MESSAGE_APP_CFG_TAG_SEND_TIME   (0x5A5AU << 16)
/* cfg_word high 16-bit tag for COMM_ENABLE records.
   COMM_ENABLE配置记录在cfg_word高16位使用标记。 */
#define MESSAGE_APP_CFG_TAG_TX_ENABLE   (0x5A5BU << 16)
/* cfg_word high 16-bit tag for IMU temp-control records.
   IMU温控配置记录在cfg_word高16位使用标记。 */
#define MESSAGE_APP_CFG_TAG_IMU_TEMP    (0x5A5CU << 16)
#define MESSAGE_APP_CFG_TAG_MASK        (0xFFFF0000U)
#define MESSAGE_APP_CFG_VALUE_MASK      (0x0000FFFFU)

/* Unified 8-byte binary command frame:
   [0]=0x0F [1]=0xA5 [2]=cmd [3..6]=payload [7]=0xAA.
   统一8字节二进制命令帧   [0]=0x0F [1]=0xA5 [2]=cmd [3..6]=参数 [7]=0xAA*/
#define MESSAGE_APP_CMD_HEAD0                 (0x0FU)
#define MESSAGE_APP_CMD_HEAD1                 (0xA5U)
#define MESSAGE_APP_CMD_TAIL                  (0xAAU)

/* Command IDs used by USB/UART/CAN command parser.
   USB/UART/CAN解析共用的命令ID。*/
#define MESSAGE_APP_CMD_COMM_ENABLE           (0x01U)
#define MESSAGE_APP_CMD_MODE_SWITCH           (0x02U)
#define MESSAGE_APP_CMD_SEND_TIME             (0x03U)
#define MESSAGE_APP_CMD_IMU_TEMP_CTRL         (0x04U)
#define MESSAGE_APP_CMD_GET_STATUS            (0x05U)
#define MESSAGE_APP_CMD_IMU_CALIB             (0x06U)
#define MESSAGE_APP_CMD_IMU_REBOOT            (0x07U)
#define MESSAGE_APP_CMD_IMU_SAVE_PARAM        (0x08U)
#define MESSAGE_APP_CMD_MCU_REBOOT            (0x09U)
#define MESSAGE_APP_CMD_UART1_FORCE_TX        (0x0AU)
#define MESSAGE_APP_CMD_POSE_TEST             (0x0BU)

/* IMU calibration sub-command values.
   IMU校准子命令*/
#define MESSAGE_APP_IMU_CALIB_ACCEL           (0x01U)
#define MESSAGE_APP_IMU_CALIB_GYRO            (0x02U)

/* Internal request operation IDs.
   内部请求操作码*/
#define MESSAGE_APP_REQ_OP_SET_MODE           (0x01U)
#define MESSAGE_APP_REQ_OP_SET_SEND_TIME      (0x02U)
#define MESSAGE_APP_REQ_OP_SET_COMM_ENABLE    (0x03U)
#define MESSAGE_APP_REQ_OP_SET_IMU_TEMP       (0x04U)
#define MESSAGE_APP_REQ_OP_GET_STATUS         (0x05U)
#define MESSAGE_APP_REQ_OP_IMU_CALIB          (0x06U)
#define MESSAGE_APP_REQ_OP_IMU_REBOOT         (0x07U)
#define MESSAGE_APP_REQ_OP_IMU_SAVE_PARAM     (0x08U)
#define MESSAGE_APP_REQ_OP_MCU_REBOOT         (0x09U)
#define MESSAGE_APP_REQ_OP_SET_UART1_FORCE_TX (0x0AU)
#define MESSAGE_APP_REQ_OP_SET_POSE_TEST      (0x0BU)

/* Delay before full MCU reset to allow ACK frame flush.
   整机复位前延时，确保ACK先发出。 */
#define MESSAGE_APP_MCU_REBOOT_DELAY_MS       (20U)
/* Boot parameter CAN frame tags.
   上电参数CAN广播帧标签。 */
#define MESSAGE_APP_BOOT_CAN_TAG_CORE         (0xB0U)
#define MESSAGE_APP_BOOT_CAN_TAG_IMU          (0xB1U)
#define MESSAGE_APP_BOOT_CAN_TAG_VERSION      (0xB2U)

/* ACK status codes for command feedback.
   命令反馈状态码。*/
#define MESSAGE_APP_ACK_OK                    (0x00U)
#define MESSAGE_APP_ACK_INVALID_PARAM         (0x01U)
#define MESSAGE_APP_ACK_UNSUPPORTED           (0x02U)
#define MESSAGE_APP_ACK_EXEC_FAIL             (0x03U)

/**
 * @brief Append-only non-volatile configuration record (16 bytes).
 * @brief 追加写非易失配置记录（16字节）。
 * cfg_word / cfg_word_inv:
 * - payload and its bitwise inverse for power-loss integrity check.
 * - 配置值及其按位取反，用于掉电完整性校验。
 * seq:
 * - monotonic sequence number to identify latest valid record.
 * - 递增序号，用于定位最新有效记录。
 * magic:
 * - constant signature to identify records owned by this module.
 * - 固定签名，用于识别本模块记录。
 */
typedef struct
{
  uint32_t cfg_word;
  uint32_t cfg_word_inv;
  uint32_t seq;
  uint32_t magic;
} message_app_cfg_record_t;

/**
 * @brief Runtime request item passed from ISR/producer to task consumer.
 * @brief 运行时请求项，从ISR/生产者投递到任务消费者。
 */
typedef struct
{
  uint8_t op;
  uint8_t source;
  uint8_t cmd;
  uint8_t arg0;
  uint32_t value;
} message_app_req_t;

/* Request queue handle owned by message task.
   由message任务持有的请求队列句柄。*/
static osMessageQueueId_t g_req_queue = NULL;

/* Boot/runtime mode state.
   上电目标模式与当前运行模式状态。*/
static uint8_t g_boot_mode_loaded = 0U;
static message_comm_mode_t g_boot_mode = MESSAGE_COMM_CAN;
static message_comm_mode_t g_active_mode = MESSAGE_COMM_CAN;

/* SEND_TIME state.
   SEND_TIME状态：当前生效值 + 下次上电生效值。*/
static uint32_t g_send_time_ms = MESSAGE_APP_SEND_TIME_DEFAULT_MS;
static uint32_t g_send_time_next_ms = MESSAGE_APP_SEND_TIME_DEFAULT_MS;
static uint8_t g_tx_enable = 1U;
static uint8_t g_uart1_always_tx_enable = 0U;
static uint8_t g_pose_test_enable = 0U;
static uint8_t g_imu_temp_enable_cfg = 0U;
static uint16_t g_imu_temp_target_cdeg_cfg = IMU_APP_TEMP_CTRL_DEFAULT_CDEG;

/* UART TX debug counters for ACK/telemetry visibility.
   UART鍙戦€侀摼璺皟璇曡鏁板櫒锛岀敤浜庣‘璁CK/閬ユ祴鏄惁鐪熸鍙戝嚭銆?*/
volatile uint32_t g_message_uart_tx_try_cnt = 0U;
volatile uint32_t g_message_uart_tx_ok_cnt = 0U;
volatile uint32_t g_message_uart_tx_fail_cnt = 0U;
volatile int32_t g_message_uart_tx_last_ret = 0;
volatile uint16_t g_message_uart_tx_last_len = 0U;

/* Flash config save diagnostic counters (watch in debugger). */
volatile uint32_t g_message_cfg_save_try_cnt = 0U;
volatile uint32_t g_message_cfg_save_direct_ok_cnt = 0U;
volatile uint32_t g_message_cfg_rebuild_try_cnt = 0U;
volatile uint32_t g_message_cfg_rebuild_ok_cnt = 0U;
volatile uint32_t g_message_cfg_save_fail_cnt = 0U;

/* Flash log write cursor state.
   Flash日志写入游标状*/
static uint32_t g_cfg_next_addr = MESSAGE_APP_CFG_ADDR_START;
static uint32_t g_cfg_seq = 0U;
static uint8_t g_cfg_writable = 1U;

/* Early request cache when queue is not ready yet.
   队列尚未创建时的早期请求缓存*/
static volatile uint8_t g_early_req_valid = 0U;
static volatile message_app_req_t g_early_req = {0};

/* Forward declaration for parser path that needs boot cfg snapshot.
   供解析路径提前读取上电配置快照的前置声明。 */
static void MessageApp_LoadBootModeInternal(void);
static uint8_t MessageApp_AppendCfgWordNoReload(uint32_t cfg_word);
static uint8_t MessageApp_RebuildCfgLogAndAppend(uint32_t cfg_word);
static HAL_StatusTypeDef MessageApp_SendBootCfgText(message_comm_mode_t mode);
static HAL_StatusTypeDef MessageApp_SendBootCfgCan(void);
static void MessageApp_TryBroadcastBootCfg(void);

static CAN_HandleTypeDef *MessageApp_GetCommCanHandle(void)
{
#if (MESSAGE_APP_CAN_PORT_COMM == MESSAGE_APP_CAN_PORT_CAN2)
  return &hcan2;
#else
  return &hcan1;
#endif
}

static CAN_HandleTypeDef *MessageApp_GetImuCanHandle(void)
{
#if (MESSAGE_APP_CAN_PORT_IMU == MESSAGE_APP_CAN_PORT_CAN2)
  return &hcan2;
#else
  return &hcan1;
#endif
}

/* ===== Validation Helpers / 参数校验辅助 ===== */

/* Check whether mode is a defined enum value. / 校验mode是否为已定义枚举值。 */
static uint8_t MessageApp_IsModeValid(uint8_t mode)
{
  return ((mode == (uint8_t)MESSAGE_COMM_UART) ||
          (mode == (uint8_t)MESSAGE_COMM_CAN)  ||
          (mode == (uint8_t)MESSAGE_COMM_USB));
}

/* Check whether mode can participate in switching. / 校验mode是否允许参与切换（仅CAN/UART）。 */
static uint8_t MessageApp_IsSwitchModeValid(uint8_t mode)
{
  return ((mode == (uint8_t)MESSAGE_COMM_UART) ||
          (mode == (uint8_t)MESSAGE_COMM_CAN));
}

/* Check whether request source is valid. / 校验请求来源是否合法。 */
static uint8_t MessageApp_IsSourceValid(uint8_t source)
{
  return ((source == (uint8_t)MESSAGE_SRC_UART) ||
          (source == (uint8_t)MESSAGE_SRC_CAN)  ||
          (source == (uint8_t)MESSAGE_SRC_USB));
}

/* Check whether source is allowed to submit mode-switch command.
 * 校验来源是否允许提交模式切换命令。 */
static uint8_t MessageApp_IsSwitchSourceValid(uint8_t source)
{
  return ((source == (uint8_t)MESSAGE_SRC_UART) ||
          (source == (uint8_t)MESSAGE_SRC_CAN)  ||
          (source == (uint8_t)MESSAGE_SRC_USB));
}

/* Validate SEND_TIME range. / 校验SEND_TIME是否在合法范围。 */
static uint8_t MessageApp_IsSendTimeValid(uint32_t send_time_ms)
{
  return ((send_time_ms >= MESSAGE_APP_SEND_TIME_MIN_MS) &&
          (send_time_ms <= MESSAGE_APP_SEND_TIME_MAX_MS));
}

/* Validate COMM_ENABLE state. / 校验COMM_ENABLE状态值。 */
static uint8_t MessageApp_IsTxEnableValid(uint8_t tx_enable)
{
  return ((tx_enable == 0U) || (tx_enable == 1U));
}

/* ===== Config Word Encoding/Decoding / 配置字编解码 ===== */

/**
 * @brief Legacy mode records use low values without high tag.
 * @brief 历史模式记录使用低位值（高位无标签）。
 */
static uint8_t MessageApp_IsModeCfgWord(uint32_t cfg_word)
{
  if ((cfg_word & MESSAGE_APP_CFG_TAG_MASK) != 0U)
  {
    return 0U;
  }

  return MessageApp_IsModeValid((uint8_t)cfg_word);
}

/**
 * @brief Check whether cfg_word is a SEND_TIME tagged record.
 * @brief 判断cfg_word是否为SEND_TIME标记记录。
 */
static uint8_t MessageApp_IsSendTimeCfgWord(uint32_t cfg_word)
{
  return ((cfg_word & MESSAGE_APP_CFG_TAG_MASK) == MESSAGE_APP_CFG_TAG_SEND_TIME);
}

/**
 * @brief Decode SEND_TIME from cfg_word.
 * @brief 从cfg_word解码SEND_TIME。
 * @retval 1 解码成功。
 */
static uint8_t MessageApp_DecodeSendTimeCfgWord(uint32_t cfg_word, uint32_t *send_time_ms)
{
  uint32_t value;

  if ((send_time_ms == NULL) || (MessageApp_IsSendTimeCfgWord(cfg_word) == 0U))
  {
    return 0U;
  }

  value = (cfg_word & MESSAGE_APP_CFG_VALUE_MASK);
  if (MessageApp_IsSendTimeValid(value) == 0U)
  {
    return 0U;
  }

  *send_time_ms = value;
  return 1U;
}

/**
 * @brief Encode SEND_TIME into tagged cfg_word.
 * @brief 将SEND_TIME编码为带标签cfg_word。
 */
static uint32_t MessageApp_EncodeSendTimeCfgWord(uint32_t send_time_ms)
{
  return (MESSAGE_APP_CFG_TAG_SEND_TIME | (send_time_ms & MESSAGE_APP_CFG_VALUE_MASK));
}

/**
 * @brief Check whether cfg_word is a COMM_ENABLE tagged record.
 * @brief 判断cfg_word是否为COMM_ENABLE标记记录。
 */
static uint8_t MessageApp_IsTxEnableCfgWord(uint32_t cfg_word)
{
  return ((cfg_word & MESSAGE_APP_CFG_TAG_MASK) == MESSAGE_APP_CFG_TAG_TX_ENABLE);
}

/**
 * @brief Decode COMM_ENABLE from cfg_word.
 * @brief 从cfg_word解码COMM_ENABLE。
 * @retval 1 解码成功。
 */
static uint8_t MessageApp_DecodeTxEnableCfgWord(uint32_t cfg_word, uint8_t *tx_enable)
{
  uint32_t value;

  if ((tx_enable == NULL) || (MessageApp_IsTxEnableCfgWord(cfg_word) == 0U))
  {
    return 0U;
  }

  value = (cfg_word & MESSAGE_APP_CFG_VALUE_MASK);
  if ((value != 0U) && (value != 1U))
  {
    return 0U;
  }

  *tx_enable = (uint8_t)value;
  return 1U;
}

/**
 * @brief Encode COMM_ENABLE into tagged cfg_word.
 * @brief 将COMM_ENABLE编码为带标签cfg_word。
 */
static uint32_t MessageApp_EncodeTxEnableCfgWord(uint8_t tx_enable)
{
  return (MESSAGE_APP_CFG_TAG_TX_ENABLE | ((uint32_t)tx_enable & MESSAGE_APP_CFG_VALUE_MASK));
}

/**
 * @brief Check whether cfg_word is an IMU-temp tagged record.
 * @brief 判断cfg_word是否为IMU温控标记记录。
 */
static uint8_t MessageApp_IsImuTempCfgWord(uint32_t cfg_word)
{
  return ((cfg_word & MESSAGE_APP_CFG_TAG_MASK) == MESSAGE_APP_CFG_TAG_IMU_TEMP);
}

/**
 * @brief Decode IMU temperature-control config from cfg_word.
 * @brief 从cfg_word解码IMU温控配置。
 * Low 16-bit packing:
 * - bit0   : enable (0/1)
 * - bit1-15: target_cdeg
 * 低16位打包格式：
 * - bit0   : 使能位（0/1）
 * - bit1-15: 目标温度cdeg
 * @retval 1 解码成功。
 */
static uint8_t MessageApp_DecodeImuTempCfgWord(uint32_t cfg_word,
                                               uint8_t *enable,
                                               uint16_t *target_cdeg)
{
  uint16_t raw_value;
  uint8_t decoded_enable;
  uint16_t decoded_target;

  if ((enable == NULL) ||
      (target_cdeg == NULL) ||
      (MessageApp_IsImuTempCfgWord(cfg_word) == 0U))
  {
    return 0U;
  }

  raw_value = (uint16_t)(cfg_word & MESSAGE_APP_CFG_VALUE_MASK);
  decoded_enable = (uint8_t)(raw_value & 0x0001U);
  decoded_target = (uint16_t)(raw_value >> 1);

  if ((MessageApp_IsTxEnableValid(decoded_enable) == 0U) ||
      (decoded_target > IMU_APP_TEMP_CTRL_MAX_CDEG))
  {
    return 0U;
  }

  *enable = decoded_enable;
  *target_cdeg = decoded_target;
  return 1U;
}

/**
 * @brief Encode IMU temperature-control config into tagged cfg_word.
 * @brief 将IMU温控配置编码为带标签cfg_word。
 */
static uint32_t MessageApp_EncodeImuTempCfgWord(uint8_t enable, uint16_t target_cdeg)
{
  uint16_t packed = (uint16_t)((((uint16_t)target_cdeg) << 1) | (uint16_t)(enable & 0x01U));
  return (MESSAGE_APP_CFG_TAG_IMU_TEMP | (uint32_t)packed);
}

/* ===== Parsing Helpers / 解析辅助 ===== */

/**
 * @brief Uppercase ASCII letters for case-insensitive match.
 * @brief 将ASCII字母转大写，用于大小写无关匹配。
 */
static uint8_t MessageApp_ToUpper(uint8_t ch)
{
  if ((ch >= (uint8_t)'a') && (ch <= (uint8_t)'z'))
  {
    return (uint8_t)(ch - ((uint8_t)'a' - (uint8_t)'A'));
  }
  return ch;
}

/**
 * @brief Search token in byte stream, case-insensitive.
 * @brief 在字节流中查找token，忽略大小写。
 */
static uint8_t MessageApp_FindTokenIgnoreCase(const uint8_t *data, uint16_t len, const char *token)
{
  uint16_t i;
  uint16_t j;
  uint16_t token_len = 0U;

  while (token[token_len] != '\0')
  {
    token_len++;
  }

  if ((data == NULL) || (len == 0U) || (token_len == 0U) || (len < token_len))
  {
    return 0U;
  }

  for (i = 0U; i <= (uint16_t)(len - token_len); i++)
  {
    uint8_t matched = 1U;

    for (j = 0U; j < token_len; j++)
    {
      if (MessageApp_ToUpper(data[i + j]) != MessageApp_ToUpper((uint8_t)token[j]))
      {
        matched = 0U;
        break;
      }
    }

    if (matched != 0U)
    {
      return 1U;
    }
  }

  return 0U;
}

/**
 * @brief Parse switch target mode from payload.
 * @brief 从数据载荷中解析目标切换模式。
 * Supported input format / 支持输入格式:
 * 1) Binary frame / 二进制帧: 0x0F 0x4D mode xx xx xx xx 0xAA
 * 2) Text command / 文本命令: MODE=UART or MODE=CAN
 */
static message_comm_mode_t MessageApp_ParseSwitchModeFromPayload(const uint8_t *data, uint16_t len)
{
  if ((data == NULL) || (len == 0U))
  {
    return (message_comm_mode_t)0U;
  }

  if ((len >= 8U) && (data[0] == 0x0FU) && (data[1] == 0x4DU) && (data[7] == 0xAAU))
  {
    if (MessageApp_IsSwitchModeValid(data[2]) != 0U)
    {
      return (message_comm_mode_t)data[2];
    }
  }

  if (MessageApp_FindTokenIgnoreCase(data, len, "MODE=UART") != 0U)
  {
    return MESSAGE_COMM_UART;
  }

  if (MessageApp_FindTokenIgnoreCase(data, len, "MODE=CAN") != 0U)
  {
    return MESSAGE_COMM_CAN;
  }

  return (message_comm_mode_t)0U;
}

/**
 * @brief Parse unsigned integer after a token, case-insensitive token match.
 * @brief 在指定token后解析无符号整数（token忽略大小写）。
 */
static uint8_t MessageApp_ParseU32AfterToken(const uint8_t *data,
                                             uint16_t len,
                                             const char *token,
                                             uint32_t *out_value)
{
  uint16_t i;
  uint16_t j;
  uint16_t token_len = 0U;

  if ((data == NULL) || (token == NULL) || (out_value == NULL) || (len == 0U))
  {
    return 0U;
  }

  while (token[token_len] != '\0')
  {
    token_len++;
  }

  if ((token_len == 0U) || (len < token_len))
  {
    return 0U;
  }

  for (i = 0U; i <= (uint16_t)(len - token_len); i++)
  {
    uint8_t matched = 1U;
    uint32_t value = 0U;
    uint8_t digit_found = 0U;

    for (j = 0U; j < token_len; j++)
    {
      if (MessageApp_ToUpper(data[i + j]) != MessageApp_ToUpper((uint8_t)token[j]))
      {
        matched = 0U;
        break;
      }
    }

    if (matched == 0U)
    {
      continue;
    }

    j = (uint16_t)(i + token_len);
    while ((j < len) && ((data[j] == (uint8_t)' ') || (data[j] == (uint8_t)'\t')))
    {
      j++;
    }

    while ((j < len) && (data[j] >= (uint8_t)'0') && (data[j] <= (uint8_t)'9'))
    {
      value = (value * 10U) + (uint32_t)(data[j] - (uint8_t)'0');
      digit_found = 1U;
      j++;
    }

    if (digit_found != 0U)
    {
      *out_value = value;
      return 1U;
    }
  }

  return 0U;
}

/**
 * @brief Parse unified control command from USB/UART/CAN payload.
 * @brief 解析USB/UART/CAN统一控制命令。
 */
static uint8_t MessageApp_ParseControlCommand(const uint8_t *data,
                                              uint16_t len,
                                              message_comm_src_t source,
                                              message_app_req_t *out_req)
{
  uint32_t value;
  uint16_t temp_target_cdeg = IMU_APP_TEMP_CTRL_DEFAULT_CDEG;
  message_comm_mode_t mode;

  if ((data == NULL) || (len == 0U) || (out_req == NULL))
  {
    return 0U;
  }

  out_req->op = 0U;
  out_req->source = (uint8_t)source;
  out_req->cmd = 0U;
  out_req->arg0 = 0U;
  out_req->value = 0U;

  /* Binary command frame path.
     二进制命令帧解析路径。*/
  if ((len >= 8U) &&
      (data[0] == MESSAGE_APP_CMD_HEAD0) &&
      (data[1] == MESSAGE_APP_CMD_HEAD1) &&
      (data[7] == MESSAGE_APP_CMD_TAIL))
  {
    out_req->cmd = data[2];

    switch (data[2])
    {
      case MESSAGE_APP_CMD_COMM_ENABLE:
        out_req->op = MESSAGE_APP_REQ_OP_SET_COMM_ENABLE;
        out_req->arg0 = (data[3] != 0U) ? 1U : 0U;
        return 1U;

      case MESSAGE_APP_CMD_MODE_SWITCH:
        out_req->op = MESSAGE_APP_REQ_OP_SET_MODE;
        out_req->arg0 = data[3];
        return 1U;

      case MESSAGE_APP_CMD_SEND_TIME:
        out_req->op = MESSAGE_APP_REQ_OP_SET_SEND_TIME;
        out_req->value = ((uint32_t)data[3]) |
                         ((uint32_t)data[4] << 8) |
                         ((uint32_t)data[5] << 16) |
                         ((uint32_t)data[6] << 24);
        return 1U;

      case MESSAGE_APP_CMD_IMU_TEMP_CTRL:
        out_req->op = MESSAGE_APP_REQ_OP_SET_IMU_TEMP;
        out_req->arg0 = (data[3] != 0U) ? 1U : 0U;
        out_req->value = ((uint32_t)data[4]) | ((uint32_t)data[5] << 8);
        return 1U;

      case MESSAGE_APP_CMD_GET_STATUS:
        out_req->op = MESSAGE_APP_REQ_OP_GET_STATUS;
        return 1U;

      case MESSAGE_APP_CMD_IMU_CALIB:
        out_req->op = MESSAGE_APP_REQ_OP_IMU_CALIB;
        out_req->arg0 = data[3];
        return 1U;

      case MESSAGE_APP_CMD_IMU_REBOOT:
        out_req->op = MESSAGE_APP_REQ_OP_IMU_REBOOT;
        return 1U;

      case MESSAGE_APP_CMD_IMU_SAVE_PARAM:
        out_req->op = MESSAGE_APP_REQ_OP_IMU_SAVE_PARAM;
        return 1U;

      case MESSAGE_APP_CMD_MCU_REBOOT:
        out_req->op = MESSAGE_APP_REQ_OP_MCU_REBOOT;
        return 1U;

      case MESSAGE_APP_CMD_UART1_FORCE_TX:
        out_req->op = MESSAGE_APP_REQ_OP_SET_UART1_FORCE_TX;
        out_req->arg0 = (data[3] != 0U) ? 1U : 0U;
        out_req->value = out_req->arg0;
        return 1U;

      case MESSAGE_APP_CMD_POSE_TEST:
        out_req->op = MESSAGE_APP_REQ_OP_SET_POSE_TEST;
        out_req->arg0 = (data[3] != 0U) ? 1U : 0U;
        out_req->value = out_req->arg0;
        return 1U;

      default:
        return 0U;
    }
  }

  /* Text command path.
     文本命令解析路径。*/
  if (MessageApp_FindTokenIgnoreCase(data, len, "COMM=ON") != 0U)
  {
    out_req->op = MESSAGE_APP_REQ_OP_SET_COMM_ENABLE;
    out_req->cmd = MESSAGE_APP_CMD_COMM_ENABLE;
    out_req->arg0 = 1U;
    return 1U;
  }

  if (MessageApp_FindTokenIgnoreCase(data, len, "COMM=OFF") != 0U)
  {
    out_req->op = MESSAGE_APP_REQ_OP_SET_COMM_ENABLE;
    out_req->cmd = MESSAGE_APP_CMD_COMM_ENABLE;
    out_req->arg0 = 0U;
    return 1U;
  }

  mode = MessageApp_ParseSwitchModeFromPayload(data, len);
  if (mode != (message_comm_mode_t)0U)
  {
    out_req->op = MESSAGE_APP_REQ_OP_SET_MODE;
    out_req->cmd = MESSAGE_APP_CMD_MODE_SWITCH;
    out_req->arg0 = (uint8_t)mode;
    return 1U;
  }

  if (MessageApp_ParseU32AfterToken(data, len, "SEND_TIME=", &value) != 0U)
  {
    out_req->op = MESSAGE_APP_REQ_OP_SET_SEND_TIME;
    out_req->cmd = MESSAGE_APP_CMD_SEND_TIME;
    out_req->value = value;
    return 1U;
  }

  if (MessageApp_ParseU32AfterToken(data, len, "IMU_TEMP_EN=", &value) != 0U)
  {
    out_req->op = MESSAGE_APP_REQ_OP_SET_IMU_TEMP;
    out_req->cmd = MESSAGE_APP_CMD_IMU_TEMP_CTRL;
    out_req->arg0 = (uint8_t)((value != 0U) ? 1U : 0U);
    MessageApp_LoadBootModeInternal();
    temp_target_cdeg = g_imu_temp_target_cdeg_cfg;
    out_req->value = temp_target_cdeg;
    return 1U;
  }

  if (MessageApp_ParseU32AfterToken(data, len, "IMU_TEMP_SET=", &value) != 0U)
  {
    out_req->op = MESSAGE_APP_REQ_OP_SET_IMU_TEMP;
    out_req->cmd = MESSAGE_APP_CMD_IMU_TEMP_CTRL;
    out_req->arg0 = 1U;
    out_req->value = value;
    return 1U;
  }

  if ((MessageApp_FindTokenIgnoreCase(data, len, "GET=STATUS") != 0U) ||
      (MessageApp_FindTokenIgnoreCase(data, len, "STATUS?") != 0U))
  {
    out_req->op = MESSAGE_APP_REQ_OP_GET_STATUS;
    out_req->cmd = MESSAGE_APP_CMD_GET_STATUS;
    return 1U;
  }

  if (MessageApp_FindTokenIgnoreCase(data, len, "IMU_CALI=ACC") != 0U)
  {
    out_req->op = MESSAGE_APP_REQ_OP_IMU_CALIB;
    out_req->cmd = MESSAGE_APP_CMD_IMU_CALIB;
    out_req->arg0 = MESSAGE_APP_IMU_CALIB_ACCEL;
    return 1U;
  }

  if (MessageApp_FindTokenIgnoreCase(data, len, "IMU_CALI=GYRO") != 0U)
  {
    out_req->op = MESSAGE_APP_REQ_OP_IMU_CALIB;
    out_req->cmd = MESSAGE_APP_CMD_IMU_CALIB;
    out_req->arg0 = MESSAGE_APP_IMU_CALIB_GYRO;
    return 1U;
  }

  if (MessageApp_FindTokenIgnoreCase(data, len, "IMU_REBOOT") != 0U)
  {
    out_req->op = MESSAGE_APP_REQ_OP_IMU_REBOOT;
    out_req->cmd = MESSAGE_APP_CMD_IMU_REBOOT;
    return 1U;
  }

  if (MessageApp_FindTokenIgnoreCase(data, len, "IMU_SAVE") != 0U)
  {
    out_req->op = MESSAGE_APP_REQ_OP_IMU_SAVE_PARAM;
    out_req->cmd = MESSAGE_APP_CMD_IMU_SAVE_PARAM;
    return 1U;
  }

  if ((MessageApp_FindTokenIgnoreCase(data, len, "MCU_REBOOT") != 0U) ||
      (MessageApp_FindTokenIgnoreCase(data, len, "SYS_REBOOT") != 0U))
  {
    out_req->op = MESSAGE_APP_REQ_OP_MCU_REBOOT;
    out_req->cmd = MESSAGE_APP_CMD_MCU_REBOOT;
    return 1U;
  }

  if (MessageApp_FindTokenIgnoreCase(data, len, "UART1_TX=ON") != 0U)
  {
    out_req->op = MESSAGE_APP_REQ_OP_SET_UART1_FORCE_TX;
    out_req->cmd = MESSAGE_APP_CMD_UART1_FORCE_TX;
    out_req->arg0 = 1U;
    out_req->value = 1U;
    return 1U;
  }

  if (MessageApp_FindTokenIgnoreCase(data, len, "UART1_TX=OFF") != 0U)
  {
    out_req->op = MESSAGE_APP_REQ_OP_SET_UART1_FORCE_TX;
    out_req->cmd = MESSAGE_APP_CMD_UART1_FORCE_TX;
    out_req->arg0 = 0U;
    out_req->value = 0U;
    return 1U;
  }

  if (MessageApp_ParseU32AfterToken(data, len, "UART1_TX=", &value) != 0U)
  {
    out_req->op = MESSAGE_APP_REQ_OP_SET_UART1_FORCE_TX;
    out_req->cmd = MESSAGE_APP_CMD_UART1_FORCE_TX;
    out_req->arg0 = (uint8_t)((value != 0U) ? 1U : 0U);
    out_req->value = out_req->arg0;
    return 1U;
  }

  if (MessageApp_FindTokenIgnoreCase(data, len, "POSE_TEST=ON") != 0U)
  {
    out_req->op = MESSAGE_APP_REQ_OP_SET_POSE_TEST;
    out_req->cmd = MESSAGE_APP_CMD_POSE_TEST;
    out_req->arg0 = 1U;
    out_req->value = 1U;
    return 1U;
  }

  if (MessageApp_FindTokenIgnoreCase(data, len, "POSE_TEST=OFF") != 0U)
  {
    out_req->op = MESSAGE_APP_REQ_OP_SET_POSE_TEST;
    out_req->cmd = MESSAGE_APP_CMD_POSE_TEST;
    out_req->arg0 = 0U;
    out_req->value = 0U;
    return 1U;
  }

  if (MessageApp_ParseU32AfterToken(data, len, "POSE_TEST=", &value) != 0U)
  {
    out_req->op = MESSAGE_APP_REQ_OP_SET_POSE_TEST;
    out_req->cmd = MESSAGE_APP_CMD_POSE_TEST;
    out_req->arg0 = (uint8_t)((value != 0U) ? 1U : 0U);
    out_req->value = out_req->arg0;
    return 1U;
  }

  return 0U;
}

/**
 * @brief Enqueue one parsed control request.
 * @brief 将解析后的控制请求入队。
 */
static void MessageApp_EnqueueRequest(const message_app_req_t *req)
{
  if (req == NULL)
  {
    return;
  }

  if (g_req_queue == NULL)
  {
    g_early_req.op = req->op;
    g_early_req.source = req->source;
    g_early_req.cmd = req->cmd;
    g_early_req.arg0 = req->arg0;
    g_early_req.value = req->value;
    g_early_req_valid = 1U;
    return;
  }

  (void)osMessageQueuePut(g_req_queue, req, 0U, 0U);
}

/* ===== Flash Record Validation / Flash记录校验 ===== */

/**
 * @brief Check whether a record slot is in erased state.
 * @brief 判断记录槽是否处于擦除态。
 */
static uint8_t MessageApp_RecordIsErased(const message_app_cfg_record_t *record)
{
  return ((record->cfg_word == 0xFFFFFFFFU) &&
          (record->cfg_word_inv == 0xFFFFFFFFU) &&
          (record->seq == 0xFFFFFFFFU) &&
          (record->magic == 0xFFFFFFFFU));
}

/**
 * @brief Validate record content and checksum fields.
 * @brief 校验记录内容和校验字段。
 */
static uint8_t MessageApp_RecordIsValid(const message_app_cfg_record_t *record)
{
  uint32_t send_time_tmp;
  uint8_t tx_enable_tmp;
  uint8_t imu_temp_enable_tmp;
  uint16_t imu_temp_target_tmp;

  if (record->magic != MESSAGE_APP_CFG_MAGIC)
  {
    return 0U;
  }

  if ((record->cfg_word ^ record->cfg_word_inv) != 0xFFFFFFFFU)
  {
    return 0U;
  }

  if (MessageApp_IsModeCfgWord(record->cfg_word) != 0U)
  {
    return 1U;
  }

  if (MessageApp_DecodeSendTimeCfgWord(record->cfg_word, &send_time_tmp) != 0U)
  {
    return 1U;
  }

  if (MessageApp_DecodeTxEnableCfgWord(record->cfg_word, &tx_enable_tmp) != 0U)
  {
    return 1U;
  }

  if (MessageApp_DecodeImuTempCfgWord(record->cfg_word,
                                      &imu_temp_enable_tmp,
                                      &imu_temp_target_tmp) != 0U)
  {
    return 1U;
  }

  return 0U;
}

/**
 * @brief Normalize legacy mode value to supported switch modes.
 * @brief 将历史模式归一化为当前支持的切换模式。
 */
static message_comm_mode_t MessageApp_NormalizeBootMode(uint8_t raw_mode)
{
  if (raw_mode == (uint8_t)MESSAGE_COMM_UART)
  {
    return MESSAGE_COMM_UART;
  }

  /* Legacy compatibility: fold stored USB mode back to CAN.
     历史兼容：若旧记录为USB模式，统一回落为CAN。*/
  return MESSAGE_COMM_CAN;
}

/**
 * @brief Load persisted communication configs from Flash log region.
 * @brief 从Flash日志区加载通信相关持久化配置。
 * Behavior / 行为说明:
 * - Reads append-only records and keeps latest valid values.
 * - 采用追加写记录方式，并使用最新有效值。
 * - 若区域已满或遇到非法数据，将禁止后续写入。
 */
static void MessageApp_LoadBootModeInternal(void)
{
  uint32_t addr;
  uint8_t found_empty = 0U;
  uint8_t last_mode_raw = (uint8_t)MESSAGE_COMM_CAN;
  uint32_t last_send_time = MESSAGE_APP_SEND_TIME_DEFAULT_MS;
  uint8_t last_tx_enable = 1U;
  uint8_t last_imu_temp_enable = 0U;
  uint16_t last_imu_temp_target_cdeg = IMU_APP_TEMP_CTRL_DEFAULT_CDEG;

  if (g_boot_mode_loaded != 0U)
  {
    return;
  }

  g_boot_mode = MESSAGE_COMM_CAN;
  g_active_mode = MESSAGE_COMM_CAN;
  g_send_time_ms = MESSAGE_APP_SEND_TIME_DEFAULT_MS;
  g_send_time_next_ms = MESSAGE_APP_SEND_TIME_DEFAULT_MS;
  g_tx_enable = 1U;
  g_uart1_always_tx_enable = 0U;
  g_imu_temp_enable_cfg = 0U;
  g_imu_temp_target_cdeg_cfg = IMU_APP_TEMP_CTRL_DEFAULT_CDEG;
  g_cfg_next_addr = MESSAGE_APP_CFG_ADDR_START;
  g_cfg_seq = 0U;
  g_cfg_writable = 1U;

  for (addr = MESSAGE_APP_CFG_ADDR_START;
       addr < MESSAGE_APP_CFG_ADDR_END;
       addr += (uint32_t)sizeof(message_app_cfg_record_t))
  {
    const message_app_cfg_record_t *record = (const message_app_cfg_record_t *)addr;

    if (MessageApp_RecordIsErased(record) != 0U)
    {
      g_cfg_next_addr = addr;
      found_empty = 1U;
      break;
    }

    if (MessageApp_RecordIsValid(record) == 0U)
    {
      g_cfg_writable = 0U;
      g_cfg_next_addr = addr;
      break;
    }

    if (MessageApp_IsModeCfgWord(record->cfg_word) != 0U)
    {
      last_mode_raw = (uint8_t)record->cfg_word;
    }
    else if (MessageApp_DecodeSendTimeCfgWord(record->cfg_word, &last_send_time) != 0U)
    {
      /* SEND_TIME record decoded.
         已解码SEND_TIME记录。 */
    }
    else if (MessageApp_DecodeTxEnableCfgWord(record->cfg_word, &last_tx_enable) != 0U)
    {
      /* COMM_ENABLE record decoded.
         已解码COMM_ENABLE记录。 */
    }
    else if (MessageApp_DecodeImuTempCfgWord(record->cfg_word,
                                             &last_imu_temp_enable,
                                             &last_imu_temp_target_cdeg) != 0U)
    {
      /* IMU temp-control record decoded.
         已解码IMU温控记录。 */
    }

    g_cfg_seq = record->seq;
    g_cfg_next_addr = addr + (uint32_t)sizeof(message_app_cfg_record_t);
  }

  if ((found_empty == 0U) && (g_cfg_next_addr >= MESSAGE_APP_CFG_ADDR_END))
  {
    g_cfg_writable = 0U;
  }

  g_boot_mode = MessageApp_NormalizeBootMode(last_mode_raw);
  g_active_mode = g_boot_mode;
  g_send_time_ms = last_send_time;
  g_send_time_next_ms = last_send_time;
  g_tx_enable = last_tx_enable;
  g_imu_temp_enable_cfg = last_imu_temp_enable;
  g_imu_temp_target_cdeg_cfg = last_imu_temp_target_cdeg;
  g_boot_mode_loaded = 1U;
}

/**
 * @brief Program one 32-bit word to Flash.
 * @brief 向Flash写入1个32位字。
 */
static uint8_t MessageApp_WriteWord(uint32_t addr, uint32_t data)
{
  if (BSP_FLASH_WriteWord(addr, data) != HAL_OK)
  {
    return 0U;
  }

  if (BSP_FLASH_ReadWord(addr) != data)
  {
    return 0U;
  }

  return 1U;
}

/**
 * @brief Append one cfg_word record into Flash log without reloading cache.
 * @brief 不刷新缓存状态，直接向Flash日志区追加一个cfg_word记录。
 */
static uint8_t MessageApp_AppendCfgWordNoReload(uint32_t cfg_word)
{
  message_app_cfg_record_t new_record;

  if (g_cfg_writable == 0U)
  {
    return 0U;
  }

  if ((g_cfg_next_addr + (uint32_t)sizeof(message_app_cfg_record_t)) > MESSAGE_APP_CFG_ADDR_END)
  {
    g_cfg_writable = 0U;
    return 0U;
  }

  if ((*((volatile uint32_t *)(g_cfg_next_addr + 0U)) != 0xFFFFFFFFU) ||
      (*((volatile uint32_t *)(g_cfg_next_addr + 4U)) != 0xFFFFFFFFU) ||
      (*((volatile uint32_t *)(g_cfg_next_addr + 8U)) != 0xFFFFFFFFU) ||
      (*((volatile uint32_t *)(g_cfg_next_addr + 12U)) != 0xFFFFFFFFU))
  {
    g_cfg_writable = 0U;
    return 0U;
  }

  new_record.cfg_word = cfg_word;
  new_record.cfg_word_inv = ~cfg_word;
  new_record.seq = g_cfg_seq + 1U;
  new_record.magic = MESSAGE_APP_CFG_MAGIC;

  if (MessageApp_WriteWord(g_cfg_next_addr + 0U, new_record.cfg_word) == 0U)
  {
    return 0U;
  }

  if (MessageApp_WriteWord(g_cfg_next_addr + 4U, new_record.cfg_word_inv) == 0U)
  {
    return 0U;
  }

  if (MessageApp_WriteWord(g_cfg_next_addr + 8U, new_record.seq) == 0U)
  {
    return 0U;
  }

  if (MessageApp_WriteWord(g_cfg_next_addr + 12U, new_record.magic) == 0U)
  {
    return 0U;
  }

  g_cfg_seq = new_record.seq;
  g_cfg_next_addr += (uint32_t)sizeof(message_app_cfg_record_t);
  if (g_cfg_next_addr >= MESSAGE_APP_CFG_ADDR_END)
  {
    g_cfg_writable = 0U;
  }

  return 1U;
}

/**
 * @brief Erase the whole config sector used by message-app log.
 * @brief 擦除message-app配置日志所在的整个Flash扇区。
 */
static uint8_t MessageApp_EraseCfgSector(void)
{
  if (BSP_FLASH_EraseByAddr(MESSAGE_APP_CFG_ADDR_START, MESSAGE_APP_CFG_ADDR_END - 1U) != HAL_OK)
  {
    return 0U;
  }

  if (BSP_FLASH_ReadWord(MESSAGE_APP_CFG_ADDR_START) != 0xFFFFFFFFU)
  {
    return 0U;
  }

  return 1U;
}

/**
 * @brief Rebuild config log with latest cached values, then append cfg_word.
 * @brief 用当前缓存的最新配置重建日志区，然后追加本次cfg_word。
 */
static uint8_t MessageApp_RebuildCfgLogAndAppend(uint32_t cfg_word)
{
  uint32_t cached_mode_word = (uint32_t)g_boot_mode;
  uint32_t cached_send_time_word = MessageApp_EncodeSendTimeCfgWord(g_send_time_next_ms);
  uint32_t cached_tx_enable_word = MessageApp_EncodeTxEnableCfgWord(g_tx_enable);
  uint32_t cached_imu_temp_word = MessageApp_EncodeImuTempCfgWord(g_imu_temp_enable_cfg,
                                                                   g_imu_temp_target_cdeg_cfg);

  if (MessageApp_EraseCfgSector() == 0U)
  {
    return 0U;
  }

  g_cfg_next_addr = MESSAGE_APP_CFG_ADDR_START;
  g_cfg_seq = 0U;
  g_cfg_writable = 1U;

  if (MessageApp_AppendCfgWordNoReload(cached_mode_word) == 0U)
  {
    return 0U;
  }

  if (MessageApp_AppendCfgWordNoReload(cached_send_time_word) == 0U)
  {
    return 0U;
  }

  if (MessageApp_AppendCfgWordNoReload(cached_tx_enable_word) == 0U)
  {
    return 0U;
  }

  if (MessageApp_AppendCfgWordNoReload(cached_imu_temp_word) == 0U)
  {
    return 0U;
  }

  if (MessageApp_AppendCfgWordNoReload(cfg_word) == 0U)
  {
    return 0U;
  }

  return 1U;
}

/**
 * @brief Append cfg_word into Flash log, auto-recover if log is not writable.
 * @brief 向Flash日志区写入cfg_word，日志不可写时自动恢复后重试。
 */
static uint8_t MessageApp_SaveCfgWord(uint32_t cfg_word)
{
  g_message_cfg_save_try_cnt++;

  MessageApp_LoadBootModeInternal();

  if (MessageApp_AppendCfgWordNoReload(cfg_word) != 0U)
  {
    g_message_cfg_save_direct_ok_cnt++;
    return 1U;
  }

  g_message_cfg_rebuild_try_cnt++;
  if (MessageApp_RebuildCfgLogAndAppend(cfg_word) != 0U)
  {
    g_message_cfg_rebuild_ok_cnt++;
    return 1U;
  }

  g_message_cfg_save_fail_cnt++;
  return 0U;
}

/**
 * @brief Save target boot mode for next power cycle.
 * @brief 保存下次上电目标模式。
 */
static uint8_t MessageApp_SaveBootMode(message_comm_mode_t mode)
{
  uint8_t ok;

  MessageApp_LoadBootModeInternal();

  if (MessageApp_IsSwitchModeValid((uint8_t)mode) == 0U)
  {
    return 0U;
  }

  if (mode == g_boot_mode)
  {
    return 1U;
  }

  ok = MessageApp_SaveCfgWord((uint32_t)mode);
  if (ok != 0U)
  {
    /* Update next-boot target mode only.
       仅更新下次上电目标模式*/
    g_boot_mode = mode;
  }

  return ok;
}

/**
 * @brief Save COMM_ENABLE to Flash and update runtime value.
 * @brief 将COMM_ENABLE写入Flash并更新运行时值。
 */
static uint8_t MessageApp_SaveTxEnable(uint8_t enable)
{
  uint8_t normalized = (enable != 0U) ? 1U : 0U;
  uint8_t ok;

  MessageApp_LoadBootModeInternal();

  if (MessageApp_IsTxEnableValid(normalized) == 0U)
  {
    return 0U;
  }

  if (normalized == g_tx_enable)
  {
    return 1U;
  }

  ok = MessageApp_SaveCfgWord(MessageApp_EncodeTxEnableCfgWord(normalized));
  if (ok != 0U)
  {
    g_tx_enable = normalized;
  }

  return ok;
}

/**
 * @brief Save IMU temperature-control config to Flash cache.
 * @brief 将IMU温控配置保存到Flash并更新缓存值。
 */
static uint8_t MessageApp_SaveImuTempCfg(uint8_t enable, uint16_t target_cdeg)
{
  uint8_t normalized_enable = (enable != 0U) ? 1U : 0U;
  uint8_t ok;

  MessageApp_LoadBootModeInternal();

  if ((MessageApp_IsTxEnableValid(normalized_enable) == 0U) ||
      (target_cdeg > IMU_APP_TEMP_CTRL_MAX_CDEG))
  {
    return 0U;
  }

  if ((normalized_enable == g_imu_temp_enable_cfg) &&
      (target_cdeg == g_imu_temp_target_cdeg_cfg))
  {
    return 1U;
  }

  ok = MessageApp_SaveCfgWord(MessageApp_EncodeImuTempCfgWord(normalized_enable, target_cdeg));
  if (ok != 0U)
  {
    g_imu_temp_enable_cfg = normalized_enable;
    g_imu_temp_target_cdeg_cfg = target_cdeg;
  }

  return ok;
}

/* ===== Peripheral Mode Apply Helpers / 外设模式应用辅助 ===== */

/* Stop CAN RX notifications and CAN controller.
 * 关闭CAN接收中断通知并停止CAN控制器。 */
static void MessageApp_StopCan(void)
{
  CAN_HandleTypeDef *hcan = MessageApp_GetCommCanHandle();
  (void)HAL_CAN_DeactivateNotification(hcan, CAN_IT_RX_FIFO0_MSG_PENDING);
  (void)HAL_CAN_Stop(hcan);
}

/* Start CAN with filter and RX notification.
 * 按工程配置启动CAN并启用接收通知。 */
static void MessageApp_StartCan(void)
{
#if (MESSAGE_APP_CAN_PORT_COMM == MESSAGE_APP_CAN_PORT_CAN2)
  can2_filter_init();
#else
  can_filter_init();
#endif
}

/**
 * @brief Apply runtime mode at boot.
 * @brief 在上电初始化时应用运行模式。
 */
static void MessageApp_ApplyBootMode(message_comm_mode_t mode)
{
  if (mode == MESSAGE_COMM_CAN)
  {
    MessageApp_StartCan();
  }
  else
  {
    MessageApp_StopCan();
  }
}

/**
 * @brief Map command source to physical communication mode.
 * @brief 将命令来源映射到物理通信通道。
 */
static message_comm_mode_t MessageApp_SourceToCommMode(message_comm_src_t source)
{
  if (source == MESSAGE_SRC_UART)
  {
    return MESSAGE_COMM_UART;
  }
  if (source == MESSAGE_SRC_USB)
  {
    return MESSAGE_COMM_USB;
  }
  return MESSAGE_COMM_CAN;
}

/**
 * @brief Send command ACK to request source.
 * @brief 向命令来源发送执行应答。
 */
static void MessageApp_SendAck(message_comm_src_t source,
                               uint8_t cmd,
                               uint8_t status,
                               uint8_t arg0,
                               uint32_t value)
{
  if (source == MESSAGE_SRC_CAN)
  {
    uint8_t tx_data[8];
    tx_data[0] = 0xA5U;
    tx_data[1] = cmd;
    tx_data[2] = status;
    tx_data[3] = arg0;
    tx_data[4] = (uint8_t)(value & 0xFFU);
    tx_data[5] = (uint8_t)((value >> 8) & 0xFFU);
    tx_data[6] = (uint8_t)((value >> 16) & 0xFFU);
    tx_data[7] = 0x5AU;
    (void)MessageApp_SendFrame(MESSAGE_COMM_CAN, MESSAGE_APP_CAN_SWITCH_STDID, tx_data, 8U, 5U);
    return;
  }

  /* UART source gets one compact binary ACK frame for HEX tools:
     [0]=0x0F [1]=0x5A [2]=cmd [3]=status [4]=arg [5]=valL [6]=valH [7]=0xAA */
  if (source == MESSAGE_SRC_UART)
  {
    uint8_t ack_bin[8];
    ack_bin[0] = 0x0FU;
    ack_bin[1] = 0x5AU;
    ack_bin[2] = cmd;
    ack_bin[3] = status;
    ack_bin[4] = arg0;
    ack_bin[5] = (uint8_t)(value & 0xFFU);
    ack_bin[6] = (uint8_t)((value >> 8) & 0xFFU);
    ack_bin[7] = 0xAAU;
    (void)MessageApp_SendFrame(MESSAGE_COMM_UART, 0U, ack_bin, 8U, 30U);
  }

  {
    char ack_text[96];
    int ack_len = snprintf(ack_text,
                           sizeof(ack_text),
                           "ACK CMD=%u ST=%u ARG=%u VAL=%lu\r\n",
                           (unsigned int)cmd,
                           (unsigned int)status,
                           (unsigned int)arg0,
                           (unsigned long)value);

    if (ack_len > 0)
    {
      message_comm_mode_t tx_mode = MessageApp_SourceToCommMode(source);
      if ((uint16_t)ack_len > (uint16_t)sizeof(ack_text))
      {
        ack_len = (int)(sizeof(ack_text) - 1U);
      }
      (void)MessageApp_SendFrame(tx_mode, 0U, (const uint8_t *)ack_text, (uint16_t)ack_len, 30U);
    }
  }
}

/**
 * @brief Send status snapshot to request source.
 * @brief 向请求来源发送当前状态快照。
 */
static void MessageApp_SendStatus(message_comm_src_t source)
{
  uint8_t imu_temp_enable = 0U;
  uint16_t imu_temp_target_cdeg = 0U;

  IMU_App_GetTempControl(&imu_temp_enable, &imu_temp_target_cdeg);

  if (source == MESSAGE_SRC_CAN)
  {
    uint8_t tx_data[8];
    tx_data[0] = 0x5AU;
    tx_data[1] = g_tx_enable;
    tx_data[2] = (uint8_t)g_active_mode;
    tx_data[3] = (uint8_t)g_boot_mode;
    tx_data[4] = (uint8_t)(g_send_time_ms & 0xFFU);
    tx_data[5] = (uint8_t)((g_send_time_ms >> 8) & 0xFFU);
    tx_data[6] = imu_temp_enable;
    tx_data[7] = (uint8_t)((imu_temp_target_cdeg / 100U) & 0xFFU);
    (void)MessageApp_SendFrame(MESSAGE_COMM_CAN, MESSAGE_APP_CAN_SWITCH_STDID, tx_data, 8U, 5U);
  }
  else
  {
    char status_text[192];
    int status_len = snprintf(status_text,
                              sizeof(status_text),
                              "STATUS COMM=%u MODE_RUN=%u MODE_BOOT=%u SEND_CUR=%lu SEND_BOOT=%lu "
                              "IMU_TEMP_EN=%u IMU_TEMP_CDEG=%u UART1_TX=%u POSE_TEST=%u VER=%s\r\n",
                              (unsigned int)g_tx_enable,
                              (unsigned int)g_active_mode,
                              (unsigned int)g_boot_mode,
                              (unsigned long)g_send_time_ms,
                              (unsigned long)g_send_time_next_ms,
                              (unsigned int)imu_temp_enable,
                              (unsigned int)imu_temp_target_cdeg,
                              (unsigned int)g_uart1_always_tx_enable,
                              (unsigned int)g_pose_test_enable,
                              MESSAGE_APP_SW_VERSION_STR);

    if (status_len > 0)
    {
      message_comm_mode_t tx_mode = MessageApp_SourceToCommMode(source);
      if ((uint16_t)status_len > (uint16_t)sizeof(status_text))
      {
        status_len = (int)(sizeof(status_text) - 1U);
      }
      (void)MessageApp_SendFrame(tx_mode, 0U, (const uint8_t *)status_text, (uint16_t)status_len, 30U);
    }
  }
}


static HAL_StatusTypeDef MessageApp_SendBootCfgText(message_comm_mode_t mode)
{
  char boot_text[224];
  int len;

  len = snprintf(boot_text,
                 sizeof(boot_text),
                 "BOOTCFG VER=%s COMM=%u MODE_RUN=%u MODE_BOOT=%u SEND_CUR=%lu SEND_BOOT=%lu "
                 "IMU_TEMP_EN=%u IMU_TEMP_CDEG=%u UART1_TX=%u POSE_TEST=%u CFG_SEQ=%lu CFG_WR=%u\r\n",
                 MESSAGE_APP_SW_VERSION_STR,
                 (unsigned int)g_tx_enable,
                 (unsigned int)g_active_mode,
                 (unsigned int)g_boot_mode,
                 (unsigned long)g_send_time_ms,
                 (unsigned long)g_send_time_next_ms,
                 (unsigned int)g_imu_temp_enable_cfg,
                 (unsigned int)g_imu_temp_target_cdeg_cfg,
                 (unsigned int)g_uart1_always_tx_enable,
                 (unsigned int)g_pose_test_enable,
                 (unsigned long)g_cfg_seq,
                 (unsigned int)g_cfg_writable);
  if (len <= 0)
  {
    return HAL_ERROR;
  }
  if ((uint16_t)len > (uint16_t)sizeof(boot_text))
  {
    len = (int)(sizeof(boot_text) - 1U);
  }

  return MessageApp_SendFrame(mode, 0U, (const uint8_t *)boot_text, (uint16_t)len, 30U);
}

static HAL_StatusTypeDef MessageApp_SendBootCfgCan(void)
{
  HAL_StatusTypeDef status = HAL_OK;
  uint8_t frame[8] = {0U};
  uint8_t need_restore = 0U;
  uint8_t i;
  const char *version = MESSAGE_APP_SW_VERSION_STR;

  if (g_active_mode != MESSAGE_COMM_CAN)
  {
    MessageApp_StartCan();
    need_restore = 1U;
  }

  frame[0] = MESSAGE_APP_BOOT_CAN_TAG_CORE;
  frame[1] = g_tx_enable;
  frame[2] = (uint8_t)g_active_mode;
  frame[3] = (uint8_t)g_boot_mode;
  frame[4] = (uint8_t)(g_send_time_ms & 0xFFU);
  frame[5] = (uint8_t)((g_send_time_ms >> 8) & 0xFFU);
  frame[6] = (uint8_t)(g_send_time_next_ms & 0xFFU);
  frame[7] = (uint8_t)((g_send_time_next_ms >> 8) & 0xFFU);
  status = MessageApp_SendFrame(MESSAGE_COMM_CAN, MESSAGE_APP_CAN_DATA_STDID, frame, sizeof(frame), 5U);

  if (status == HAL_OK)
  {
    frame[0] = MESSAGE_APP_BOOT_CAN_TAG_IMU;
    frame[1] = g_imu_temp_enable_cfg;
    frame[2] = (uint8_t)(g_imu_temp_target_cdeg_cfg & 0xFFU);
    frame[3] = (uint8_t)((g_imu_temp_target_cdeg_cfg >> 8) & 0xFFU);
    frame[4] = g_uart1_always_tx_enable;
    frame[5] = g_pose_test_enable;
    frame[6] = (uint8_t)(g_cfg_seq & 0xFFU);
    frame[7] = (uint8_t)((g_cfg_seq >> 8) & 0xFFU);
    status = MessageApp_SendFrame(MESSAGE_COMM_CAN, MESSAGE_APP_CAN_DATA_STDID, frame, sizeof(frame), 5U);
  }

  if (status == HAL_OK)
  {
    frame[0] = MESSAGE_APP_BOOT_CAN_TAG_VERSION;
    for (i = 1U; i < 8U; i++)
    {
      frame[i] = 0U;
    }
    for (i = 0U; (i < 7U) && (version[i] != '\0'); i++)
    {
      frame[i + 1U] = (uint8_t)version[i];
    }
    status = MessageApp_SendFrame(MESSAGE_COMM_CAN, MESSAGE_APP_CAN_DATA_STDID, frame, sizeof(frame), 5U);
  }

  if (need_restore != 0U)
  {
    MessageApp_StopCan();
  }

  return status;
}

static void MessageApp_TryBroadcastBootCfg(void)
{
  (void)MessageApp_SendBootCfgText(MESSAGE_COMM_UART);
  (void)MessageApp_SendBootCfgText(MESSAGE_COMM_USB);
  (void)MessageApp_SendBootCfgCan();
}
/* ===== Public API / 对外API ===== */

message_comm_mode_t MessageApp_GetBootMode(void)
{
  MessageApp_LoadBootModeInternal();
  return g_boot_mode;
}

message_comm_mode_t MessageApp_GetActiveMode(void)
{
  MessageApp_LoadBootModeInternal();
  return g_active_mode;
}

uint32_t MessageApp_GetSendTimeMs(void)
{
  MessageApp_LoadBootModeInternal();
  return g_send_time_ms;
}

uint8_t MessageApp_GetTxEnable(void)
{
  MessageApp_LoadBootModeInternal();
  return g_tx_enable;
}

const char *MessageApp_GetSwVersion(void)
{
  return MESSAGE_APP_SW_VERSION_STR;
}

uint8_t MessageApp_GetUart1AlwaysTxEnable(void)
{
  return g_uart1_always_tx_enable;
}

uint8_t MessageApp_GetPoseTestEnable(void)
{
  return g_pose_test_enable;
}

HAL_StatusTypeDef MessageApp_SetSendTimeMsNextBoot(uint32_t send_time_ms)
{
  uint8_t ok;
  uint32_t cfg_word;

  MessageApp_LoadBootModeInternal();

  if (MessageApp_IsSendTimeValid(send_time_ms) == 0U)
  {
    return HAL_ERROR;
  }

  /*
   * Requirement: value takes effect after next reboot.
   * 要求：该设置下次上电生效。
   * Current boot period must stay unchanged.
   * 本次运行周期保持不变。 */
  if (send_time_ms == g_send_time_next_ms)
  {
    return HAL_OK;
  }

  cfg_word = MessageApp_EncodeSendTimeCfgWord(send_time_ms);
  ok = MessageApp_SaveCfgWord(cfg_word);
  if (ok == 0U)
  {
    return HAL_ERROR;
  }

  g_send_time_next_ms = send_time_ms;
  return HAL_OK;
}

HAL_StatusTypeDef MessageApp_SetTxEnable(uint8_t enable)
{
  MessageApp_LoadBootModeInternal();

  if (MessageApp_SaveTxEnable(enable) == 0U)
  {
    return HAL_ERROR;
  }

  return HAL_OK;
}

HAL_StatusTypeDef MessageApp_SetUart1AlwaysTxEnable(uint8_t enable)
{
  g_uart1_always_tx_enable = (enable != 0U) ? 1U : 0U;
  return HAL_OK;
}

HAL_StatusTypeDef MessageApp_SetPoseTestEnable(uint8_t enable)
{
  g_pose_test_enable = (enable != 0U) ? 1U : 0U;
  return HAL_OK;
}

void MessageApp_Init(void)
{
  message_app_req_t req;

  MessageApp_LoadBootModeInternal();

  /* Create request queue once.
     单次创建请求队列。*/
  if (g_req_queue == NULL)
  {
    g_req_queue = osMessageQueueNew(MESSAGE_APP_REQ_QUEUE_LEN, sizeof(message_app_req_t), NULL);
  }

  MessageApp_ApplyBootMode(g_active_mode);

  /* Apply persisted IMU temp-control config at each boot.
     每次上电应用已持久化的IMU温控配置。 */
  (void)IMU_App_SetTempControl(g_imu_temp_enable_cfg, g_imu_temp_target_cdeg_cfg);

  /* Broadcast flash-loaded parameters once at boot. */
  MessageApp_TryBroadcastBootCfg();

  /* Replay one early cached request after queue is available.
     队列就绪后回放一条早期缓存请求。*/
  if ((g_early_req_valid != 0U) && (g_req_queue != NULL))
  {
    req.op = g_early_req.op;
    req.source = g_early_req.source;
    req.cmd = g_early_req.cmd;
    req.arg0 = g_early_req.arg0;
    req.value = g_early_req.value;
    (void)osMessageQueuePut(g_req_queue, &req, 0U, 0U);
    g_early_req_valid = 0U;
  }
}

void MessageApp_Process(void)
{
  message_app_req_t req;

  if (g_req_queue == NULL)
  {
    return;
  }

  /* Drain all pending requests in current cycle.
     在当前周期内尽可能清空挂起请求。*/
  while (osMessageQueueGet(g_req_queue, &req, NULL, 0U) == osOK)
  {
    uint8_t ack_status = MESSAGE_APP_ACK_OK;
    uint8_t ack_arg0 = req.arg0;
    uint32_t ack_value = req.value;
    message_comm_src_t source = (message_comm_src_t)req.source;

    if (MessageApp_IsSourceValid(req.source) == 0U)
    {
      continue;
    }

    switch (req.op)
    {
      case MESSAGE_APP_REQ_OP_SET_MODE:
        if ((MessageApp_IsSwitchModeValid(req.arg0) == 0U) ||
            (MessageApp_IsSwitchSourceValid(req.source) == 0U))
        {
          ack_status = MESSAGE_APP_ACK_INVALID_PARAM;
        }
        else
        {
          if (MessageApp_SaveBootMode((message_comm_mode_t)req.arg0) == 0U)
          {
            ack_status = MESSAGE_APP_ACK_EXEC_FAIL;
          }
          ack_value = (uint32_t)req.arg0;
        }
        MessageApp_SendAck(source, req.cmd, ack_status, ack_arg0, ack_value);
        break;

      case MESSAGE_APP_REQ_OP_SET_SEND_TIME:
        if (MessageApp_IsSendTimeValid(req.value) == 0U)
        {
          ack_status = MESSAGE_APP_ACK_INVALID_PARAM;
        }
        else if (MessageApp_SetSendTimeMsNextBoot(req.value) != HAL_OK)
        {
          ack_status = MESSAGE_APP_ACK_EXEC_FAIL;
        }
        MessageApp_SendAck(source, req.cmd, ack_status, ack_arg0, ack_value);
        break;

      case MESSAGE_APP_REQ_OP_SET_COMM_ENABLE:
        if (MessageApp_SetTxEnable(req.arg0) != HAL_OK)
        {
          ack_status = MESSAGE_APP_ACK_EXEC_FAIL;
        }
        ack_value = (uint32_t)((req.arg0 != 0U) ? 1U : 0U);
        MessageApp_SendAck(source, req.cmd, ack_status, ack_arg0, ack_value);
        break;

      case MESSAGE_APP_REQ_OP_SET_IMU_TEMP:
        if ((req.arg0 > 1U) ||
            (req.value > IMU_APP_TEMP_CTRL_MAX_CDEG))
        {
          ack_status = MESSAGE_APP_ACK_INVALID_PARAM;
        }
        else if (MessageApp_SaveImuTempCfg(req.arg0, (uint16_t)req.value) == 0U)
        {
          ack_status = MESSAGE_APP_ACK_EXEC_FAIL;
        }
        else if (IMU_App_SetTempControl(req.arg0, (uint16_t)req.value) != HAL_OK)
        {
          ack_status = MESSAGE_APP_ACK_EXEC_FAIL;
        }
        MessageApp_SendAck(source, req.cmd, ack_status, ack_arg0, ack_value);
        break;

      case MESSAGE_APP_REQ_OP_GET_STATUS:
        MessageApp_SendStatus(source);
        MessageApp_SendAck(source, req.cmd, MESSAGE_APP_ACK_OK, 0U, 0U);
        break;

      case MESSAGE_APP_REQ_OP_IMU_CALIB:
        if (req.arg0 == MESSAGE_APP_IMU_CALIB_ACCEL)
        {
          imu_accel_calibration();
        }
        else if (req.arg0 == MESSAGE_APP_IMU_CALIB_GYRO)
        {
          imu_gyro_calibration();
        }
        else
        {
          ack_status = MESSAGE_APP_ACK_INVALID_PARAM;
        }
        MessageApp_SendAck(source, req.cmd, ack_status, ack_arg0, ack_value);
        break;

      case MESSAGE_APP_REQ_OP_IMU_REBOOT:
        imu_reboot();
        MessageApp_SendAck(source, req.cmd, ack_status, ack_arg0, 0U);
        break;

      case MESSAGE_APP_REQ_OP_IMU_SAVE_PARAM:
        imu_save_parameters();
        MessageApp_SendAck(source, req.cmd, ack_status, ack_arg0, 0U);
        break;

      case MESSAGE_APP_REQ_OP_MCU_REBOOT:
        /* ACK first, then reset whole MCU.
           先回ACK，再执行整机复位。 */
        MessageApp_SendAck(source, req.cmd, ack_status, ack_arg0, 0U);
        osDelay(MESSAGE_APP_MCU_REBOOT_DELAY_MS);
        NVIC_SystemReset();
        break;

      case MESSAGE_APP_REQ_OP_SET_UART1_FORCE_TX:
        if (MessageApp_SetUart1AlwaysTxEnable(req.arg0) != HAL_OK)
        {
          ack_status = MESSAGE_APP_ACK_EXEC_FAIL;
        }
        ack_value = (uint32_t)((req.arg0 != 0U) ? 1U : 0U);
        MessageApp_SendAck(source, req.cmd, ack_status, ack_arg0, ack_value);
        break;

      case MESSAGE_APP_REQ_OP_SET_POSE_TEST:
        if (MessageApp_SetPoseTestEnable(req.arg0) != HAL_OK)
        {
          ack_status = MESSAGE_APP_ACK_EXEC_FAIL;
        }
        ack_value = (uint32_t)((req.arg0 != 0U) ? 1U : 0U);
        MessageApp_SendAck(source, req.cmd, ack_status, ack_arg0, ack_value);
        break;

      default:
        MessageApp_SendAck(source, req.cmd, MESSAGE_APP_ACK_UNSUPPORTED, ack_arg0, ack_value);
        break;
    }
  }
}

void MessageApp_RequestMode(message_comm_mode_t target_mode, message_comm_src_t source)
{
  message_app_req_t req;

  MessageApp_LoadBootModeInternal();

  if (MessageApp_IsSwitchModeValid((uint8_t)target_mode) == 0U)
  {
    return;
  }

  if ((MessageApp_IsSourceValid((uint8_t)source) == 0U) ||
      (MessageApp_IsSwitchSourceValid((uint8_t)source) == 0U))
  {
    return;
  }

  req.op = MESSAGE_APP_REQ_OP_SET_MODE;
  req.source = (uint8_t)source;
  req.cmd = MESSAGE_APP_CMD_MODE_SWITCH;
  req.arg0 = (uint8_t)target_mode;
  req.value = (uint32_t)target_mode;

  MessageApp_EnqueueRequest(&req);
}

void MessageApp_OnUartRx(const uint8_t *data, uint16_t len)
{
  message_app_req_t req;

  if (MessageApp_ParseControlCommand(data, len, MESSAGE_SRC_UART, &req) != 0U)
  {
    MessageApp_EnqueueRequest(&req);
  }
}

void MessageApp_OnUsbRx(const uint8_t *data, uint16_t len)
{
  message_app_req_t req;

  if (MessageApp_ParseControlCommand(data, len, MESSAGE_SRC_USB, &req) != 0U)
  {
    MessageApp_EnqueueRequest(&req);
  }
}

void MessageApp_OnCanRx(const CAN_RxHeaderTypeDef *header, const uint8_t data[8])
{
  message_app_req_t req;

  if ((header == NULL) || (data == NULL))
  {
    return;
  }

  if (header->IDE != CAN_ID_STD)
  {
    return;
  }

  /*
   * Legacy compatibility:
   * if CAN switch ID carries plain mode in byte0, keep supporting it.
   * 兼容旧协议：
   * CAN切换ID在byte0直接携带模式值时，仍继续支持。   */
  if ((header->IDE == CAN_ID_STD) &&
      (header->StdId == MESSAGE_APP_CAN_SWITCH_STDID) &&
      (header->DLC >= 1U) &&
      (MessageApp_IsSwitchModeValid(data[0]) != 0U))
  {
    MessageApp_RequestMode((message_comm_mode_t)data[0], MESSAGE_SRC_CAN);
    return;
  }

  /*
   * New unified command frame on CAN:
   * - preferred control ID: MESSAGE_APP_CAN_SWITCH_STDID
   * - or binary frame marker 0x0F 0xA5 ... 0xAA in payload.
   * 新统一CAN命令帧：
   * - 推荐使用 MESSAGE_APP_CAN_SWITCH_STDID
   * - 或载荷以 0x0F 0xA5 ... 0xAA 作为命令标记。*/
  if ((header->StdId == MESSAGE_APP_CAN_SWITCH_STDID) ||
      ((header->DLC >= 8U) &&
       (data[0] == MESSAGE_APP_CMD_HEAD0) &&
       (data[1] == MESSAGE_APP_CMD_HEAD1) &&
       (data[7] == MESSAGE_APP_CMD_TAIL)))
  {
    if (MessageApp_ParseControlCommand(data, header->DLC, MESSAGE_SRC_CAN, &req) != 0U)
    {
      MessageApp_EnqueueRequest(&req);
    }
  }
}

HAL_StatusTypeDef MessageApp_SendFrame(message_comm_mode_t mode,
                                       uint32_t can_std_id,
                                       const uint8_t *data,
                                       uint16_t len,
                                       uint32_t timeout_ms)
{
  if ((MessageApp_IsModeValid((uint8_t)mode) == 0U) || (data == NULL) || (len == 0U))
  {
    return HAL_ERROR;
  }

  if (mode == MESSAGE_COMM_CAN)
  {
    CAN_TxHeaderTypeDef tx_header;
    CAN_HandleTypeDef *hcan = MessageApp_GetCommCanHandle();
    uint32_t mailbox = 0U;
    uint32_t start_tick = HAL_GetTick();

    if (len > 8U)
    {
      return HAL_ERROR;
    }

    while (HAL_CAN_GetTxMailboxesFreeLevel(hcan) == 0U)
    {
      if ((timeout_ms != 0U) && ((HAL_GetTick() - start_tick) >= timeout_ms))
      {
        return HAL_TIMEOUT;
      }
    }

    tx_header.StdId = (can_std_id != 0U) ? can_std_id : MESSAGE_APP_CAN_DATA_STDID;
    tx_header.ExtId = 0U;
    tx_header.IDE = CAN_ID_STD;
    tx_header.RTR = CAN_RTR_DATA;
    tx_header.DLC = (uint8_t)len;
    tx_header.TransmitGlobalTime = DISABLE;

    return HAL_CAN_AddTxMessage(hcan, &tx_header, (uint8_t *)data, &mailbox);
  }

  if (mode == MESSAGE_COMM_UART)
  {
    HAL_StatusTypeDef tx_ret;
    uint32_t tx_timeout = (timeout_ms == 0U) ? 100U : timeout_ms;
    g_message_uart_tx_try_cnt++;
    g_message_uart_tx_last_len = len;
    tx_ret = HAL_UART_Transmit(&huart1, (uint8_t *)data, len, tx_timeout);
    g_message_uart_tx_last_ret = (int32_t)tx_ret;

    if (tx_ret == HAL_OK)
    {
      g_message_uart_tx_ok_cnt++;
    }
    else
    {
      g_message_uart_tx_fail_cnt++;
    }

    return tx_ret;
  }

  if (mode == MESSAGE_COMM_USB)
  {
    uint32_t start_tick = HAL_GetTick();

    while (1)
    {
      uint8_t usb_ret = CDC_Transmit_FS((uint8_t *)data, len);
      if (usb_ret == USBD_OK)
      {
        return HAL_OK;
      }

      if (usb_ret != USBD_BUSY)
      {
        return HAL_ERROR;
      }

      if ((timeout_ms != 0U) && ((HAL_GetTick() - start_tick) >= timeout_ms))
      {
        return HAL_TIMEOUT;
      }

      HAL_Delay(MESSAGE_APP_USB_TX_RETRY_MS);
    }
  }

  return HAL_ERROR;
}

HAL_StatusTypeDef MessageApp_SendCurrentFrame(uint32_t can_std_id,
                                              const uint8_t *data,
                                              uint16_t len,
                                              uint32_t timeout_ms)
{
  MessageApp_LoadBootModeInternal();
  return MessageApp_SendFrame(g_active_mode, can_std_id, data, len, timeout_ms);
}

/**
 * @brief CAN FIFO0 pending callback, drains FIFO and forwards frames.
 * @brief CAN FIFO0消息挂起回调，取出FIFO并转发至解析逻辑。
 */
void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan)
{
  if (hcan == NULL)
  {
    return;
  }

  while (HAL_CAN_GetRxFifoFillLevel(hcan, CAN_RX_FIFO0) > 0U)
  {
    CAN_RxHeaderTypeDef rx_header;
    uint8_t rx_data[8] = {0};
    uint8_t route_comm;
    uint8_t route_imu;

    if (HAL_CAN_GetRxMessage(hcan, CAN_RX_FIFO0, &rx_header, rx_data) != HAL_OK)
    {
      break;
    }

    /*
     * Route by configurable CAN mapping.
     * If COMM and IMU are mapped to same CAN instance,
     * dispatch to both handlers to keep compatibility.
     */
    route_comm = (hcan->Instance == MessageApp_GetCommCanHandle()->Instance) ? 1U : 0U;
    route_imu = (hcan->Instance == MessageApp_GetImuCanHandle()->Instance) ? 1U : 0U;

    if (route_comm != 0U)
    {
      MessageApp_OnCanRx(&rx_header, rx_data);
    }

    if (route_imu != 0U)
    {
      IMU_App_OnCanRx(&rx_header, rx_data);
    }
  }
}

