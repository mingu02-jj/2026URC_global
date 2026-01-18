"""
Dual ZED-F9P bringup for rover (00B + 02B)

00B (MB00B001) : position (NavSatFix HP)
02B (MR02B001) : heading (RELPOSNED)

- Select device by USB iSerial string set in u-center:
  - MB: MB00B001
  - MR: MR02B001
- Enables only the outputs required for:
  - /<mb_ns>/fix  (needs HPPOSLLH + COV + STATUS + PVT on USB)
  - /<mr_ns>/ubx_nav_rel_pos_ned (heading) on MR
- Configures UART2 for MB->MR RTCM at 460800 and required RTCM types on MB.
"""

import launch
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, TextSubstitution
from launch_ros.actions import ComposableNodeContainer
from launch_ros.descriptions import ComposableNode


def generate_launch_description():
    log_level = LaunchConfiguration("log_level")
    device_family = LaunchConfiguration("device_family")

    mb_serial = LaunchConfiguration("mb_device_serial_string")  # MB00B001
    mr_serial = LaunchConfiguration("mr_device_serial_string")  # MR02B001

    mb_ns = LaunchConfiguration("mb_namespace")  # mb00b
    mr_ns = LaunchConfiguration("mr_namespace")  # mr02b

    args = [
        DeclareLaunchArgument("log_level", default_value=TextSubstitution(text="INFO")),
        DeclareLaunchArgument("device_family", default_value=TextSubstitution(text="F9P")),

        DeclareLaunchArgument("mb_device_serial_string", default_value=TextSubstitution(text="MB00B001")),
        DeclareLaunchArgument("mr_device_serial_string", default_value=TextSubstitution(text="MR02B001")),

        DeclareLaunchArgument("mb_namespace", default_value=TextSubstitution(text="mb00b")),
        DeclareLaunchArgument("mr_namespace", default_value=TextSubstitution(text="mr02b")),
    ]

    # NAV = 10 Hz (100 ms)
    NAV_RATE_MEAS_5HZ = 0xC8
    NAV_RATE_NAV_1 = 0x1

    # # NAV = 5 Hz( 200 ms)
    # NAV_RATE_MEAS_5HZ = 0xC8
    # NAV_RATE_NAV_1 = 0x1

    # u-blox "message rate" (divisor of NAV epochs)
    # NAV=5Hz일 때:
    #   0x1 => 10Hz (매 epoch)
    #   0x2 => 5Hz (5 epoch마다)
    #   0xA => 1Hz 10 epoch마다)
    RATE_5HZ  = 0x1

    # # NAV = 5 Hz(200ms)
    # RATE_5HZ = 0x1


    UART2_BAUD_460800 = 0x70800

    # 필요 없는 UBX 출력은 매번 0으로 강제(예전 설정 잔재 제거용)
    UBX_MSGOUT_OFF_USB = [
        "CFG_MSGOUT_UBX_ESF_MEAS_USB",
        "CFG_MSGOUT_UBX_ESF_STATUS_USB",
        "CFG_MSGOUT_UBX_MON_COMMS_USB",

        "CFG_MSGOUT_UBX_NAV_CLOCK_USB",
        "CFG_MSGOUT_UBX_NAV_DOP_USB",
        "CFG_MSGOUT_UBX_NAV_EOE_USB",
        "CFG_MSGOUT_UBX_NAV_ODO_USB",
        "CFG_MSGOUT_UBX_NAV_ORB_USB",
        "CFG_MSGOUT_UBX_NAV_POSECEF_USB",
        "CFG_MSGOUT_UBX_NAV_POSLLH_USB",
        "CFG_MSGOUT_UBX_NAV_SAT_USB",
        "CFG_MSGOUT_UBX_NAV_SIG_USB",
        "CFG_MSGOUT_UBX_NAV_SVIN_USB",
        "CFG_MSGOUT_UBX_NAV_TIMEUTC_USB",
        "CFG_MSGOUT_UBX_NAV_VELECEF_USB",
        "CFG_MSGOUT_UBX_NAV_VELNED_USB",
        "CFG_MSGOUT_UBX_NAV_HPPOSECEF_USB",

        "CFG_MSGOUT_UBX_RXM_COR_USB",
        "CFG_MSGOUT_UBX_RXM_MEASX_USB",
        "CFG_MSGOUT_UBX_RXM_RAWX_USB",
        "CFG_MSGOUT_UBX_RXM_SPARTN_USB",
        "CFG_MSGOUT_UBX_RXM_SPARTNKEY_USB",

        "CFG_MSGOUT_UBX_SEC_SIG_USB",
        "CFG_MSGOUT_UBX_SEC_SIGLOG_USB",
    ]
    off_ubx_usb = [{k: 0x0} for k in UBX_MSGOUT_OFF_USB]

    # ----------------------------
    # MB (00B): position + RTCM out
    # ----------------------------
    params_mb = [
        {"DEVICE_FAMILY": device_family},
        {"DEVICE_SERIAL_STRING": mb_serial},
        {"FRAME_ID": "gnss_mb_link"},

        {"CFG_RATE_MEAS": NAV_RATE_MEAS_5HZ},
        {"CFG_RATE_NAV": NAV_RATE_NAV_1},

        # UART2: output RTCM only to MR @ 460800
        {"CFG_UART2_BAUDRATE": UART2_BAUD_460800},
        {"CFG_UART2INPROT_NMEA": False},
        {"CFG_UART2INPROT_RTCM3X": False},
        {"CFG_UART2INPROT_UBX": False},
        {"CFG_UART2OUTPROT_NMEA": False},
        {"CFG_UART2OUTPROT_RTCM3X": True},
        {"CFG_UART2OUTPROT_UBX": False},
    ]

    # 1) 먼저 OFF 강제
    params_mb += off_ubx_usb

    # 2) MB->MR RTCM (nav=5Hz에서 0x1이면 5Hz)
    params_mb += [
        {"CFG_MSGOUT_RTCM_3X_TYPE1074_UART2": RATE_5HZ},
        {"CFG_MSGOUT_RTCM_3X_TYPE1084_UART2": RATE_5HZ},
        {"CFG_MSGOUT_RTCM_3X_TYPE1094_UART2": RATE_5HZ},
        {"CFG_MSGOUT_RTCM_3X_TYPE1124_UART2": RATE_5HZ},
        {"CFG_MSGOUT_RTCM_3X_TYPE1230_UART2": RATE_5HZ},
        {"CFG_MSGOUT_RTCM_3X_TYPE4072_0_UART2": RATE_5HZ},
    ]

    # 3) /fix용 UBX만 ON (ublox_nav_sat_fix_hp_node가 사용)
    params_mb += [
        {"CFG_MSGOUT_UBX_NAV_HPPOSLLH_USB": RATE_5HZ},
        {"CFG_MSGOUT_UBX_NAV_COV_USB":      RATE_5HZ},
        {"CFG_MSGOUT_UBX_NAV_STATUS_USB":   RATE_5HZ},
        {"CFG_MSGOUT_UBX_NAV_PVT_USB":      RATE_5HZ},

        # MB에서는 RELPOSNED 필요 없으면 OFF
        {"CFG_MSGOUT_UBX_NAV_RELPOSNED_USB": 0x0},

        # (선택) RTCM 들어오는지 확인하고 싶으면 1Hz만
        {"CFG_MSGOUT_UBX_RXM_RTCM_USB": RATE_5HZ},
    ]

    # ----------------------------
    # MR (02B): heading + RTCM in
    # ----------------------------
    params_mr = [
        {"DEVICE_FAMILY": device_family},
        {"DEVICE_SERIAL_STRING": mr_serial},
        {"FRAME_ID": "gnss_mr_link"},

        {"CFG_RATE_MEAS": NAV_RATE_MEAS_5HZ},
        {"CFG_RATE_NAV": NAV_RATE_NAV_1},

        # UART2: receive RTCM only from MB @ 460800
        {"CFG_UART2_BAUDRATE": UART2_BAUD_460800},
        {"CFG_UART2INPROT_NMEA": False},
        {"CFG_UART2INPROT_RTCM3X": True},
        {"CFG_UART2INPROT_UBX": False},
        {"CFG_UART2OUTPROT_NMEA": False},
        {"CFG_UART2OUTPROT_RTCM3X": False},
        {"CFG_UART2OUTPROT_UBX": False},
    ]

    # 1) 먼저 OFF 강제
    params_mr += off_ubx_usb

    # 2) MR은 /fix를 만들지 않으므로 fix용 UBX는 OFF 유지, 헤딩만 ON
    params_mr += [
        {"CFG_MSGOUT_UBX_NAV_HPPOSLLH_USB": 0x0},
        {"CFG_MSGOUT_UBX_NAV_COV_USB":      0x0},
        {"CFG_MSGOUT_UBX_NAV_STATUS_USB":   0x0},
        {"CFG_MSGOUT_UBX_NAV_PVT_USB":      0x0},   # 검증 필요하면 RATE_1HZ로 바꾸면 됨

        {"CFG_MSGOUT_UBX_NAV_RELPOSNED_USB": RATE_5HZ},

        # (선택) MR이 RTCM 받는지 확인하고 싶으면 1Hz만
        {"CFG_MSGOUT_UBX_RXM_RTCM_USB": RATE_5HZ},
    ]

    # MB container (dgnss + navsatfix)
    container_mb = ComposableNodeContainer(
        name="ublox_mb00b_container",
        namespace="",
        package="rclcpp_components",
        executable="component_container_mt",
        arguments=["--ros-args", "--log-level", log_level],
        respawn=True,
        respawn_delay=2.0,
        composable_node_descriptions=[
            ComposableNode(
                package="ublox_dgnss_node",
                plugin="ublox_dgnss::UbloxDGNSSNode",
                name="ublox_dgnss",
                namespace=mb_ns,
                parameters=params_mb,
            ),
            ComposableNode(
                package="ublox_nav_sat_fix_hp_node",
                plugin="ublox_nav_sat_fix_hp::UbloxNavSatHpFixNode",
                name="ublox_nav_sat_fix_hp",
                namespace=mb_ns,
            ),
        ],
        output="screen",
    )

    # MR container (dgnss only)
    container_mr = ComposableNodeContainer(
        name="ublox_mr02b_container",
        namespace="",
        package="rclcpp_components",
        executable="component_container_mt",
        arguments=["--ros-args", "--log-level", log_level],
        respawn=True,
        respawn_delay=2.0,
        composable_node_descriptions=[
            ComposableNode(
                package="ublox_dgnss_node",
                plugin="ublox_dgnss::UbloxDGNSSNode",
                name="ublox_dgnss",
                namespace=mr_ns,
                parameters=params_mr,
            ),
        ],
        output="screen",
    )

    return launch.LaunchDescription(args + [container_mb, container_mr])


