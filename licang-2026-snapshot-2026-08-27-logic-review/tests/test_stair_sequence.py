import unittest
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]


class StairSequenceContractTest(unittest.TestCase):
    def read(self, relative):
        return (ROOT / relative).read_text(encoding="utf-8-sig")

    def test_public_contract_and_build_integration(self):
        stair_h = self.read("App/stair_sequence.h")
        cmake = self.read("CMakeLists.txt")
        cmake_armcc = self.read("CMakeLists_armcc.txt")
        uvprojx = self.read("MDK-ARM/chassis_motor.uvprojx")

        for group in range(5, 13):
            self.assertIn(f"STAIR_GROUP_{group}", stair_h)
        self.assertIn("STAIR_SERVO_TIMEOUT_MS 20000U", stair_h)
        self.assertIn("STAIR_SEARCH_TIMEOUT_MS 5000U", stair_h)
        self.assertIn("STAIR_VISION_POLL_MS 1U", stair_h)
        self.assertIn("STAIR_SEARCH_CONTROL_MS 20U", stair_h)
        self.assertIn(
            "STAIR_SEARCH_FORWARD_RPM GRAY_ALIGN_APPROACH_RPM", stair_h
        )
        self.assertIn("STAIR_SEQUENCE_ERROR_TURNTABLE", stair_h)
        self.assertIn("STAIR_SEQUENCE_ERROR_IMU", stair_h)
        for state in (
            "STAIR_SEQUENCE_PART1_SEARCH1",
            "STAIR_SEQUENCE_PART1_TURN1",
            "STAIR_SEQUENCE_PART2_SEARCH4",
            "STAIR_SEQUENCE_PART3_TURN2",
        ):
            self.assertIn(state, stair_h)
        self.assertIn("App/stair_sequence.c", cmake)
        self.assertIn("App/stair_sequence.c", cmake_armcc)
        self.assertIn("../App/stair_sequence.c", uvprojx)
        self.assertIn("../App/stair_sequence.h", uvprojx)

    def test_stair_reuses_shared_modules_but_not_other_business_sequences(self):
        stair_c = self.read("App/stair_sequence.c")

        for forbidden in (
            "BallSequence_",
            "RoundPillar_",
            "WarehouseControl",
            "ZDT_",
            "ZDT_MoveRelative",
            "MotionControl_MovePolarSegmentMm",
            "HAL_Delay",
        ):
            self.assertNotIn(forbidden, stair_c)
        self.assertIn("GrayAlign_Run()", stair_c)
        self.assertIn("ServoAction_RunGroup", stair_c)
        self.assertIn("Turntable_IsReady()", stair_c)
        self.assertIn("Turntable_MoveOneSlotAndWait", stair_c)
        self.assertNotIn("Warehouse_BallCount", stair_c)
        self.assertNotIn("Warehouse_State", stair_c)

    def test_visual_search_starts_with_request_and_stops_on_reply(self):
        stair_h = self.read("App/stair_sequence.h")
        stair_c = self.read("App/stair_sequence.c")
        search_start = stair_c.index(
            "static StairSearchResult StairSequence_SearchForwardForRedBall"
        )
        search_end = stair_c.index(
            "static StairSequenceStatus StairSequence_MapSearchResult"
        )
        search = stair_c[search_start:search_end]

        self.assertIn("typedef enum", stair_c)
        for result in (
            "STAIR_SEARCH_NOT_FOUND",
            "STAIR_SEARCH_FOUND",
            "STAIR_SEARCH_CANCELED",
            "STAIR_SEARCH_MOTOR_ERROR",
            "STAIR_SEARCH_MAIX_UART_ERROR",
            "STAIR_SEARCH_IMU_ERROR",
        ):
            self.assertIn(result, stair_c)
        self.assertIn("STAIR_SEARCH_TIMEOUT_MS 5000U", stair_h)
        self.assertIn("STAIR_VISION_POLL_MS 1U", stair_h)
        self.assertIn("STAIR_SEARCH_CONTROL_MS 20U", stair_h)
        self.assertIn("STAIR_SEARCH_FORWARD_RPM", search)
        self.assertIn("MotionControl_GetHeadingCorrection", search)
        self.assertNotIn("MotionControl_ResetHeadingReference", search)
        self.assertNotIn("MAIXCAM_REQUEST_TIMEOUT_MS", search)

        request = search.index(
            "MaixCamLink_SendRequest(MAIXCAM_COLOR_RED)"
        )
        first_speed = search.index("MotionControl_SetBodySpeed")
        self.assertLess(request, first_speed)
        reply = search.index("MaixCamLink_TakeReply()")
        found_stop = search.index(
            "StairSequence_SearchStop(STAIR_SEARCH_FOUND)"
        )
        self.assertLess(reply, found_stop)
        self.assertIn("osDelay(STAIR_VISION_POLL_MS)", search)

    def test_part_order_has_no_fixed_distance_moves(self):
        stair_c = self.read("App/stair_sequence.c")
        part1_start = stair_c.index(
            "static StairSequenceStatus StairSequence_RunPart1"
        )
        part2_start = stair_c.index(
            "static StairSequenceState StairSequence_Part2SearchState"
        )
        part3_start = stair_c.index(
            "static StairSequenceStatus StairSequence_RunPart3"
        )
        part1 = stair_c[part1_start:part2_start]
        part2 = stair_c[part2_start:part3_start]
        part3 = stair_c[part3_start:]

        self.assertLess(
            part1.index("STAIR_SEQUENCE_PART1_G5"),
            part1.index("STAIR_SEQUENCE_PART1_SEARCH1"),
        )
        self.assertLess(
            part1.index("STAIR_SEQUENCE_PART1_SEARCH1"),
            part1.index("STAIR_GROUP_6"),
        )
        self.assertLess(
            part1.index("STAIR_GROUP_6"),
            part1.index("STAIR_SEQUENCE_PART1_SEARCH2"),
        )
        self.assertLess(
            part1.index("STAIR_SEQUENCE_PART1_SEARCH2"),
            part1.index("STAIR_SEQUENCE_PART1_G7"),
        )
        self.assertEqual(part1.count("STAIR_GROUP_6"), 2)

        for state in (
            "STAIR_SEQUENCE_PART2_SEARCH1",
            "STAIR_SEQUENCE_PART2_SEARCH2",
            "STAIR_SEQUENCE_PART2_SEARCH3",
            "STAIR_SEQUENCE_PART2_SEARCH4",
        ):
            self.assertIn(state, part2)
        self.assertIn("attempt < 4U", part2)
        self.assertIn("STAIR_GROUP_8", part2)
        self.assertIn("STAIR_GROUP_9", part2)
        self.assertIn("STAIR_GROUP_10", part2)

        self.assertLess(
            part3.index("STAIR_SEQUENCE_PART3_G11"),
            part3.index("STAIR_SEQUENCE_PART3_SEARCH1"),
        )
        self.assertLess(
            part3.index("STAIR_SEQUENCE_PART3_SEARCH1"),
            part3.index("STAIR_GROUP_12"),
        )
        self.assertLess(
            part3.index("STAIR_GROUP_12"),
            part3.index("STAIR_SEQUENCE_PART3_SEARCH2"),
        )
        self.assertIn("STAIR_SEQUENCE_PART3_G12_1", part3)
        self.assertIn("STAIR_SEQUENCE_PART3_G12_2", part3)

        for forbidden in (
            "MotionControl_MovePolarSegmentMm",
            "STAIR_SEQUENCE_PART1_MOVE",
            "STAIR_SEQUENCE_PART2_MOVE",
            "STAIR_SEQUENCE_PART3_MOVE",
            "90U",
            "117U",
            "90 mm",
            "117 mm",
        ):
            self.assertNotIn(forbidden, stair_c)

    def test_pickup_groups_turn_one_slot_and_allow_stop_cancel(self):
        stair_c = self.read("App/stair_sequence.c")
        pickup_start = stair_c.index(
            "static StairSequenceStatus StairSequence_RunPickupGroup"
        )
        pickup_end = stair_c.index(
            "static StairSearchResult StairSequence_SearchStop"
        )
        pickup = stair_c[pickup_start:pickup_end]

        for group in ("STAIR_GROUP_6", "STAIR_GROUP_9", "STAIR_GROUP_12"):
            self.assertIn(group, pickup)
        self.assertIn("ServoAction_RunGroup", pickup)
        self.assertIn("StairSequence_TurntableCancelCheck", pickup)
        self.assertIn(
            "Turntable_MoveOneSlotAndWait(StairSequence_TurntableCancelCheck)",
            pickup,
        )
        self.assertIn("TURNTABLE_STATUS_CANCELED", pickup)
        self.assertIn("TURNTABLE_STATUS_ERROR_ARGUMENT", pickup)
        self.assertIn("TURNTABLE_STATUS_ERROR_UART", pickup)
        self.assertIn("TURNTABLE_STATUS_ERROR_TIMEOUT", pickup)
        self.assertIn("STAIR_SEQUENCE_ERROR_TURNTABLE", pickup)
        self.assertLess(
            pickup.index("ServoAction_RunGroup"),
            pickup.index("Turntable_MoveOneSlotAndWait"),
        )
        self.assertIn("MotionControl_StopRequested", pickup)

    def test_uart_and_chassis_integration(self):
        uart_h = self.read("App/uart_command.h")
        uart_c = self.read("App/uart_command.c")
        freertos_c = self.read("Core/Src/freertos.c")

        self.assertIn("CHASSIS_CMD_STAIR", uart_h)
        self.assertIn('strcmp(command, "STAIR")', uart_c)
        self.assertIn('UartCommand_Send("OK STAIR\\r\\n")', uart_c)
        self.assertIn('"STAIR = stair test sequence', uart_c)
        self.assertIn('#include "stair_sequence.h"', freertos_c)
        self.assertIn("command.type == CHASSIS_CMD_STAIR", freertos_c)
        self.assertIn("stair_result = StairSequence_Run()", freertos_c)
        self.assertIn(
            "stair_result == STAIR_SEQUENCE_ERROR_TURNTABLE", freertos_c
        )
        self.assertIn("result = MOTION_ERROR_IMU_LOST", freertos_c)
        self.assertIn("ChassisTask_Ready = 1U", freertos_c)


if __name__ == "__main__":
    unittest.main()
