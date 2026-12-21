from .fts_communication_base import FTSCommunicationBase
from .fts_communication_eCAN import FTSCommunicationECAN
from .fts_communication_ethernet import FTSCommunicationEthernet
from .fts_communication_ixxat_can import FTSCommunicationIXXATCAN

def create_fts_communication(communication_type, **kwargs):
    if communication_type == "ethercat_ecan":
        return FTSCommunicationECAN(**kwargs)
    elif communication_type == "ethernet":
        return FTSCommunicationEthernet(**kwargs)
    elif communication_type == "ixxat_can":
        return FTSCommunicationIXXATCAN(**kwargs)
    else:
        raise ValueError(f"Unsupported communication type: {communication_type}")