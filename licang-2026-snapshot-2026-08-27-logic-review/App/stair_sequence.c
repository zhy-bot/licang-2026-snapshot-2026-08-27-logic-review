#include "stair_sequence.h"

#include "cmsis_os.h"
#include "jy61p.h"
#include "maixcam_link.h"
#include "motor_control.h"
#include "motion_control.h"
#include "servo_action.h"
#include "turntable_control.h"

typedef enum
{
  STAIR_SEARCH_NOT_FOUND = 0,
  STAIR_SEARCH_FOUND,
  STAIR_SEARCH_CANCELED,
  STAIR_SEARCH_MOTOR_ERROR,
  STAIR_SEARCH_MAIX_UART_ERROR,
  STAIR_SEARCH_IMU_ERROR
} StairSearchResult;

volatile StairSequenceState StairSequence_State = STAIR_SEQUENCE_IDLE;

static StairSequenceStatus StairSequence_Stop(void)
{
  if (MotionControl_SetBodySpeed(0.0f, 0.0f, 0.0f) != HAL_OK)
  {
    (void)MotorControl_StopAll();
    return STAIR_SEQUENCE_ERROR_MOTOR;
  }

  return STAIR_SEQUENCE_OK;
}

static StairSequenceStatus StairSequence_RunGroup(uint8_t group)
{
  ServoActionStatus servo_status;

  if (MotionControl_StopRequested != 0U)
  {
    return STAIR_SEQUENCE_CANCELED_BY_STOP;
  }

  servo_status = ServoAction_RunGroup(group, 1U, STAIR_SERVO_TIMEOUT_MS);
  if (servo_status != SERVO_ACTION_OK)
  {
    return STAIR_SEQUENCE_ERROR_SERVO;
  }

  if (MotionControl_StopRequested != 0U)
  {
    return STAIR_SEQUENCE_CANCELED_BY_STOP;
  }

  return STAIR_SEQUENCE_OK;
}

static uint8_t StairSequence_TurntableCancelCheck(void)
{
  return MotionControl_StopRequested != 0U;
}

static void StairSequence_SetTurntableState(void)
{
  switch (StairSequence_State)
  {
    case STAIR_SEQUENCE_PART1_G6_1:
      StairSequence_State = STAIR_SEQUENCE_PART1_TURN1;
      break;

    case STAIR_SEQUENCE_PART1_G6_2:
      StairSequence_State = STAIR_SEQUENCE_PART1_TURN2;
      break;

    case STAIR_SEQUENCE_PART2_G9:
      StairSequence_State = STAIR_SEQUENCE_PART2_TURN;
      break;

    case STAIR_SEQUENCE_PART3_G12_1:
      StairSequence_State = STAIR_SEQUENCE_PART3_TURN1;
      break;

    case STAIR_SEQUENCE_PART3_G12_2:
      StairSequence_State = STAIR_SEQUENCE_PART3_TURN2;
      break;

    default:
      break;
  }
}

static StairSequenceStatus StairSequence_RunPickupGroup(uint8_t group)
{
  ServoActionStatus servo_status;
  TurntableStatus turntable_status;

  if ((group != STAIR_GROUP_6) &&
      (group != STAIR_GROUP_9) &&
      (group != STAIR_GROUP_12))
  {
    return STAIR_SEQUENCE_ERROR_TURNTABLE;
  }

  if (MotionControl_StopRequested != 0U)
  {
    return STAIR_SEQUENCE_CANCELED_BY_STOP;
  }

  if (Turntable_IsReady() == 0U)
  {
    return STAIR_SEQUENCE_ERROR_TURNTABLE;
  }

  servo_status = ServoAction_RunGroup(group, 1U, STAIR_SERVO_TIMEOUT_MS);
  if (servo_status != SERVO_ACTION_OK)
  {
    return STAIR_SEQUENCE_ERROR_SERVO;
  }

  if (MotionControl_StopRequested != 0U)
  {
    return STAIR_SEQUENCE_CANCELED_BY_STOP;
  }

  StairSequence_SetTurntableState();
  turntable_status = Turntable_MoveOneSlotAndWait(StairSequence_TurntableCancelCheck);
  if (turntable_status == TURNTABLE_STATUS_CANCELED)
  {
    return STAIR_SEQUENCE_CANCELED_BY_STOP;
  }

  switch (turntable_status)
  {
    case TURNTABLE_STATUS_OK:
      break;

    case TURNTABLE_STATUS_ERROR_ARGUMENT:
    case TURNTABLE_STATUS_ERROR_UART:
    case TURNTABLE_STATUS_ERROR_TIMEOUT:
    default:
      return STAIR_SEQUENCE_ERROR_TURNTABLE;
  }

  if (MotionControl_StopRequested != 0U)
  {
    return STAIR_SEQUENCE_CANCELED_BY_STOP;
  }

  return STAIR_SEQUENCE_OK;
}

static StairSearchResult StairSequence_SearchStop(StairSearchResult result)
{
  if (StairSequence_Stop() != STAIR_SEQUENCE_OK)
  {
    return STAIR_SEARCH_MOTOR_ERROR;
  }

  return result;
}

static StairSearchResult StairSequence_SearchForwardForRedBall(void)
{
  uint32_t search_start_tick;
  uint32_t last_control_tick;
  uint32_t now_tick;
  float heading_correction;

  if (MotionControl_StopRequested != 0U)
  {
    return StairSequence_SearchStop(STAIR_SEARCH_CANCELED);
  }

  if (Jy61P_IsOnline(500U) == 0U)
  {
    return StairSequence_SearchStop(STAIR_SEARCH_IMU_ERROR);
  }

  /*
   * The camera request must be accepted before the chassis is allowed to
   * move.  The request itself clears any stale reply in MaixCamLink.
   */
  if (MaixCamLink_SendRequest(MAIXCAM_COLOR_RED) != MAIXCAM_LINK_OK)
  {
    return STAIR_SEARCH_MAIX_UART_ERROR;
  }

  if (Jy61P_IsOnline(500U) == 0U)
  {
    return StairSequence_SearchStop(STAIR_SEARCH_IMU_ERROR);
  }

  heading_correction =
      MotionControl_GetHeadingCorrection(STAIR_SEARCH_FORWARD_RPM);
  if (MotionControl_SetBodySpeed(STAIR_SEARCH_FORWARD_RPM,
                                 0.0f,
                                 heading_correction) != HAL_OK)
  {
    return StairSequence_SearchStop(STAIR_SEARCH_MOTOR_ERROR);
  }

  search_start_tick = HAL_GetTick();
  last_control_tick = search_start_tick;

  for (;;)
  {
    now_tick = HAL_GetTick();

    if (MotionControl_StopRequested != 0U)
    {
      return StairSequence_SearchStop(STAIR_SEARCH_CANCELED);
    }

    /*
     * A valid reply is handled before any other normal branch so the motors
     * are stopped as soon as the visual target is reported.
     */
    if (MaixCamLink_TakeReply() != 0U)
    {
      return StairSequence_SearchStop(STAIR_SEARCH_FOUND);
    }

    if ((now_tick - search_start_tick) >= STAIR_SEARCH_TIMEOUT_MS)
    {
      return StairSequence_SearchStop(STAIR_SEARCH_NOT_FOUND);
    }

    if ((now_tick - last_control_tick) >= STAIR_SEARCH_CONTROL_MS)
    {
      last_control_tick = now_tick;

      if (Jy61P_IsOnline(500U) == 0U)
      {
        return StairSequence_SearchStop(STAIR_SEARCH_IMU_ERROR);
      }

      heading_correction =
          MotionControl_GetHeadingCorrection(STAIR_SEARCH_FORWARD_RPM);
      if (MotionControl_SetBodySpeed(STAIR_SEARCH_FORWARD_RPM,
                                     0.0f,
                                     heading_correction) != HAL_OK)
      {
        return StairSequence_SearchStop(STAIR_SEARCH_MOTOR_ERROR);
      }
    }

    osDelay(STAIR_VISION_POLL_MS);
  }
}

static StairSequenceStatus StairSequence_MapSearchResult(
    StairSearchResult search_result)
{
  switch (search_result)
  {
    case STAIR_SEARCH_FOUND:
    case STAIR_SEARCH_NOT_FOUND:
      return STAIR_SEQUENCE_OK;

    case STAIR_SEARCH_CANCELED:
      return STAIR_SEQUENCE_CANCELED_BY_STOP;

    case STAIR_SEARCH_MOTOR_ERROR:
      return STAIR_SEQUENCE_ERROR_MOTOR;

    case STAIR_SEARCH_MAIX_UART_ERROR:
      return STAIR_SEQUENCE_ERROR_MAIX_UART;

    case STAIR_SEARCH_IMU_ERROR:
      return STAIR_SEQUENCE_ERROR_IMU;

    default:
      return STAIR_SEQUENCE_ERROR_MOTOR;
  }
}

static StairSequenceStatus StairSequence_RunPart1(void)
{
  StairSequenceStatus status;
  StairSearchResult search_result;

  StairSequence_State = STAIR_SEQUENCE_PART1_G5;
  status = StairSequence_RunGroup(STAIR_GROUP_5);
  if (status != STAIR_SEQUENCE_OK)
  {
    return status;
  }

  StairSequence_State = STAIR_SEQUENCE_PART1_SEARCH1;
  search_result = StairSequence_SearchForwardForRedBall();
  status = StairSequence_MapSearchResult(search_result);
  if (status != STAIR_SEQUENCE_OK)
  {
    return status;
  }

  if (search_result == STAIR_SEARCH_FOUND)
  {
    StairSequence_State = STAIR_SEQUENCE_PART1_G6_1;
    status = StairSequence_RunPickupGroup(STAIR_GROUP_6);
    if (status != STAIR_SEQUENCE_OK)
    {
      return status;
    }
  }

  StairSequence_State = STAIR_SEQUENCE_PART1_SEARCH2;
  search_result = StairSequence_SearchForwardForRedBall();
  status = StairSequence_MapSearchResult(search_result);
  if (status != STAIR_SEQUENCE_OK)
  {
    return status;
  }

  if (search_result == STAIR_SEARCH_FOUND)
  {
    StairSequence_State = STAIR_SEQUENCE_PART1_G6_2;
    status = StairSequence_RunPickupGroup(STAIR_GROUP_6);
    if (status != STAIR_SEQUENCE_OK)
    {
      return status;
    }
  }

  StairSequence_State = STAIR_SEQUENCE_PART1_G7;
  return StairSequence_RunGroup(STAIR_GROUP_7);
}

static StairSequenceState StairSequence_Part2SearchState(uint8_t attempt)
{
  switch (attempt)
  {
    case 0U:
      return STAIR_SEQUENCE_PART2_SEARCH1;

    case 1U:
      return STAIR_SEQUENCE_PART2_SEARCH2;

    case 2U:
      return STAIR_SEQUENCE_PART2_SEARCH3;

    default:
      return STAIR_SEQUENCE_PART2_SEARCH4;
  }
}

static StairSequenceStatus StairSequence_RunPart2(void)
{
  StairSequenceStatus status;
  StairSearchResult search_result;
  uint8_t attempt;

  for (attempt = 0U; attempt < 4U; ++attempt)
  {
    StairSequence_State = STAIR_SEQUENCE_PART2_G8;
    status = StairSequence_RunGroup(STAIR_GROUP_8);
    if (status != STAIR_SEQUENCE_OK)
    {
      return status;
    }

    StairSequence_State = StairSequence_Part2SearchState(attempt);
    search_result = StairSequence_SearchForwardForRedBall();
    status = StairSequence_MapSearchResult(search_result);
    if (status != STAIR_SEQUENCE_OK)
    {
      return status;
    }

    if (search_result == STAIR_SEARCH_FOUND)
    {
      StairSequence_State = STAIR_SEQUENCE_PART2_G9;
      status = StairSequence_RunPickupGroup(STAIR_GROUP_9);
      if (status != STAIR_SEQUENCE_OK)
      {
        return status;
      }
      break;
    }
  }

  StairSequence_State = STAIR_SEQUENCE_PART2_G10;
  return StairSequence_RunGroup(STAIR_GROUP_10);
}

static StairSequenceStatus StairSequence_RunPart3(void)
{
  StairSequenceStatus status;
  StairSearchResult search_result;

  StairSequence_State = STAIR_SEQUENCE_PART3_G11;
  status = StairSequence_RunGroup(STAIR_GROUP_11);
  if (status != STAIR_SEQUENCE_OK)
  {
    return status;
  }

  StairSequence_State = STAIR_SEQUENCE_PART3_SEARCH1;
  search_result = StairSequence_SearchForwardForRedBall();
  status = StairSequence_MapSearchResult(search_result);
  if (status != STAIR_SEQUENCE_OK)
  {
    return status;
  }

  if (search_result == STAIR_SEARCH_FOUND)
  {
    StairSequence_State = STAIR_SEQUENCE_PART3_G12_1;
    status = StairSequence_RunPickupGroup(STAIR_GROUP_12);
    if (status != STAIR_SEQUENCE_OK)
    {
      return status;
    }
  }

  StairSequence_State = STAIR_SEQUENCE_PART3_SEARCH2;
  search_result = StairSequence_SearchForwardForRedBall();
  status = StairSequence_MapSearchResult(search_result);
  if (status != STAIR_SEQUENCE_OK)
  {
    return status;
  }

  if (search_result == STAIR_SEARCH_FOUND)
  {
    StairSequence_State = STAIR_SEQUENCE_PART3_G12_2;
    status = StairSequence_RunPickupGroup(STAIR_GROUP_12);
    if (status != STAIR_SEQUENCE_OK)
    {
      return status;
    }
  }

  return STAIR_SEQUENCE_OK;
}

static StairSequenceStatus StairSequence_Finalize(StairSequenceStatus status)
{
  StairSequenceStatus stop_status;

  stop_status = StairSequence_Stop();
  if ((status == STAIR_SEQUENCE_OK) &&
      (stop_status != STAIR_SEQUENCE_OK))
  {
    status = stop_status;
  }

  if (status == STAIR_SEQUENCE_OK)
  {
    StairSequence_State = STAIR_SEQUENCE_DONE;
  }
  else if (status == STAIR_SEQUENCE_CANCELED_BY_STOP)
  {
    StairSequence_State = STAIR_SEQUENCE_CANCELED;
  }
  else
  {
    StairSequence_State = STAIR_SEQUENCE_ERROR;
  }

  return status;
}

StairSequenceStatus StairSequence_Run(void)
{
  GrayAlignStatus gray_status;
  StairSequenceStatus status;

  if (Turntable_IsReady() == 0U)
  {
    return StairSequence_Finalize(STAIR_SEQUENCE_ERROR_TURNTABLE);
  }

  StairSequence_State = STAIR_SEQUENCE_ALIGNING;
  gray_status = GrayAlign_Run();
  if (gray_status == GRAY_ALIGN_CANCELED)
  {
    return StairSequence_Finalize(STAIR_SEQUENCE_CANCELED_BY_STOP);
  }

  if (gray_status == GRAY_ALIGN_ERROR_MOTOR_UART)
  {
    return StairSequence_Finalize(STAIR_SEQUENCE_ERROR_MOTOR);
  }

  if (gray_status == GRAY_ALIGN_ERROR_IMU)
  {
    return StairSequence_Finalize(STAIR_SEQUENCE_ERROR_IMU);
  }

  if (gray_status != GRAY_ALIGN_OK)
  {
    return StairSequence_Finalize(STAIR_SEQUENCE_ERROR_GRAY_ALIGN);
  }

  status = StairSequence_RunPart1();
  if (status != STAIR_SEQUENCE_OK)
  {
    return StairSequence_Finalize(status);
  }

  status = StairSequence_RunPart2();
  if (status != STAIR_SEQUENCE_OK)
  {
    return StairSequence_Finalize(status);
  }

  status = StairSequence_RunPart3();
  return StairSequence_Finalize(status);
}
