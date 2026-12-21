import rospy
from aidin_msgs.msg import AidinFTSBase
from aidin_msgs.srv import SetFTSZeroset, SetFTSZerosetResponse
from fts_communication import create_fts_communication
import numpy as np

BIAS_FLAG_MAX = 10

class FTSInterface:
    def __init__(self, node_handle, communication_type):
        self.node_handle = node_handle
        self.fts_name = rospy.get_param(f"aidin_fts_interface/{communication_type}/topic_name", [])
        self.fts_num = len(self.fts_name)

        self.f = [np.zeros(3) for _ in range(self.fts_num)]
        self.f_bias = [np.zeros(3) for _ in range(self.fts_num)]
        self.tq = [np.zeros(3) for _ in range(self.fts_num)]
        self.tq_bias = [np.zeros(3) for _ in range(self.fts_num)]
        self.acc_lin = [np.zeros(3) for _ in range(self.fts_num)]
        self.acc_ang = [np.zeros(3) for _ in range(self.fts_num)]
        self.baseT = [np.eye(3) for _ in range(self.fts_num)]
        self.transformedT = [np.eye(3) for _ in range(self.fts_num)]
        self.flag_bias_count = [0] * self.fts_num
        self.flag_fts_moving = [False] * self.fts_num

        self.fts_pub = []
        self.fts_zeroset_server = []

        for i, name in enumerate(self.fts_name):
            rospy.loginfo(f"[Aidin FTS Load] name: {name}, comm_type: {communication_type}")
            self.fts_zeroset_server.append(
                rospy.Service(f"aidin_fts_interface/{name}/Zeroset", SetFTSZeroset, self.callbackFTSZeroset)
            )
            self.fts_pub.append(
                rospy.Publisher(f"aidin_fts_interface/{name}/measured", AidinFTSBase, queue_size=10)
            )

    def callbackFTSZeroset(self, req):
        rospy.loginfo(f"Aidin FTS - {req.target_fts_num} zeroset command!")
        self.zero_set_fts()
        return SetFTSZerosetResponse(success=True)

    def loadFTSInterfaceFromConfig(self, communication_type):
        if communication_type == "ethercat_ecan":
            print(f"aidin_fts_interface/{communication_type}/model_name")
            model_name = rospy.get_param(f"aidin_fts_interface/{communication_type}/model_name")
            ip = rospy.get_param(f"aidin_fts_interface/{communication_type}/ip")
            port = rospy.get_param(f"aidin_fts_interface/{communication_type}/port")
            id_list = rospy.get_param(f"aidin_fts_interface/{communication_type}/id")
            self.fts_interface = create_fts_communication(communication_type, model_name=model_name, ip=ip, port=port, id_list=id_list)
        
        elif communication_type == "ethernet":
            ip = rospy.get_param(f"aidin_fts_interface/{communication_type}/ip")
            port = rospy.get_param(f"aidin_fts_interface/{communication_type}/port")
            self.fts_interface = create_fts_communication(communication_type, ip=ip, port=port)
        
        elif communication_type == "ixxat_can":
            print("communication_type: ixxat_can")
            channel = rospy.get_param(f"aidin_fts_interface/{communication_type}/channel")
            bitrate = rospy.get_param(f"aidin_fts_interface/{communication_type}/bitrate")
            model_name = rospy.get_param(f"aidin_fts_interface/{communication_type}/model_name")
            id_list = rospy.get_param(f"aidin_fts_interface/{communication_type}/id")
            self.fts_interface = create_fts_communication(communication_type, model_name=model_name, channel=channel, bitrate=bitrate, id_list=id_list)
        
        else:
            rospy.logerr("Invalid 'communication_type' parameter")

    def readFTSValue(self):
        if self.fts_interface.read():
            for i in range(self.fts_num):
                ft_value = self.fts_interface.getFTValue(i)  
                acc_value = self.fts_interface.getAccValue(i)  

                if not self.flag_fts_moving[i]:
                    self.f[i] = self.baseT[i] @ np.array(ft_value[:3])
                    self.tq[i] = self.baseT[i] @ np.array(ft_value[3:])
                    self.acc_lin[i] = self.baseT[i] @ np.array(acc_value[:3])
                    self.acc_ang[i] = self.baseT[i] @ np.array(acc_value[3:])
                else:
                    self.f[i] = self.transformedT[i] @ np.array(ft_value[:3])
                    self.tq[i] = self.transformedT[i] @ np.array(ft_value[3:])
                    self.acc_lin[i] = self.transformedT[i] @ np.array(acc_value[:3])
                    self.acc_ang[i] = self.transformedT[i] @ np.array(acc_value[3:])

                if self.flag_bias_count[i] < BIAS_FLAG_MAX:
                    self.f_bias[i] = self.f[i]
                    self.tq_bias[i] = self.tq[i]
                    self.flag_bias_count[i] += 1
                    return False

            return True
        else:
            return False

    def publishFTSTopic(self):
        for i in range(self.fts_num):
            out = AidinFTSBase()
            out.header.stamp = rospy.Time.now()
            out.header.frame_id = self.fts_name[i]

            out.wrench.force.x = self.f[i][0] - self.f_bias[i][0]
            out.wrench.force.y = self.f[i][1] - self.f_bias[i][1]
            out.wrench.force.z = self.f[i][2] - self.f_bias[i][2]
            out.wrench.torque.x = self.tq[i][0] - self.tq_bias[i][0]
            out.wrench.torque.y = self.tq[i][1] - self.tq_bias[i][1]
            out.wrench.torque.z = self.tq[i][2] - self.tq_bias[i][2]

            self.fts_pub[i].publish(out)


    def cleanup(self):
        # 여기에 필요한 정리 작업을 추가하세요
        if hasattr(self, 'fts_interface') and self.fts_interface:
            # fts_interface의 정리 메서드 호출 (있다면)
            if hasattr(self.fts_interface, 'close'):
                self.fts_interface.close()
        
        # 퍼블리셔 종료
        for pub in self.fts_pub:
            pub.unregister()
        
        # 서비스 서버 종료
        for server in self.fts_zeroset_server:
            server.shutdown()

        rospy.loginfo(f"Cleaned up FTS interface for {self.fts_name}")