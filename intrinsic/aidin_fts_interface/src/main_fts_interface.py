#!/usr/bin/env python3

import rospy
import signal
import sys
import threading
from fts_interface import FTSInterface

# 전역 변수로 종료 플래그 추가
shutdown_flag = threading.Event()

def signal_handler(sig, frame):
    rospy.loginfo("Ctrl+C pressed. Shutting down...")
    shutdown_flag.set()
    rospy.signal_shutdown("Ctrl+C pressed")

def cleanup(fts_interfaces):
    rospy.loginfo("Cleaning up resources...")
    for fts_interface in fts_interfaces:
        fts_interface.cleanup()
    rospy.loginfo("Cleanup complete")

def main():
    node_name = "aidin_fts_interface"
    rospy.init_node(node_name, anonymous=True)
    
    rospy.loginfo(f"[ROS node Start] {node_name}")

    # Ctrl+C 시그널 핸들러 등록
    signal.signal(signal.SIGINT, signal_handler)

    # FTS 목록 가져오기
    fts_list = rospy.get_param("~fts_list", [])
    if not fts_list:
        rospy.logerr("Failed to retrieve 'fts_list' parameter")
        return
    
    # FTS 인터페이스 생성
    fts_interfaces = []
    for communication_type in fts_list:
        rospy.loginfo(f"[FTS interface] {communication_type}")
        fts_interface = FTSInterface(rospy.get_param, communication_type)
        fts_interface.loadFTSInterfaceFromConfig(communication_type)
        fts_interfaces.append(fts_interface)

    rate = rospy.Rate(1000)  # 100Hz로 설정, 필요에 따라 조정 가능

    try:
        while not shutdown_flag.is_set() and not rospy.is_shutdown():
            for fts_interface in fts_interfaces:
                fts_interface.readFTSValue()
                fts_interface.publishFTSTopic()
            
            # rate.sleep()
    except Exception as e:
        rospy.logerr(f"An error occurred: {e}")
    finally:
        cleanup(fts_interfaces)
        rospy.loginfo("ROS node shutting down")
        sys.exit(0)

if __name__ == "__main__":
    main()