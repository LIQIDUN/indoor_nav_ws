"""Use the existing MAVROS raw channel. No second FCU transport is opened."""
import math
import struct

from mavros.mavlink import convert_to_bytes
from mavros_msgs.msg import Mavlink
from pymavlink.dialects.v20 import ardupilotmega as ap

FCU_COMPONENT = 1
OACT_ID = 20000
OACT_CRC_EXTRA = 230
OACT = struct.Struct('<Q24f')


class OactReference(ap.MAVLink_message):
    """Field order follows the Phase 1 firmware's generated MAVLink definition."""
    def __init__(self, time_usec, values):
        super().__init__(OACT_ID, 'OACT_TRAJECTORY_FULL')
        self.payload = OACT.pack(time_usec, *values)

    def pack(self, mav, force_mavlink1=False):
        return self._pack(mav, OACT_CRC_EXTRA, self.payload, force_mavlink1=False)


class MavrosWire:
    def __init__(self, publisher, system_id, sender_id):
        self.publisher = publisher
        self.target = system_id
        self.codec = ap.MAVLink(None, srcSystem=sender_id, srcComponent=191)
        self.decoder = ap.MAVLink(None)
        self.last_usec = -1

    def decode(self, message):
        if message.framing_status != Mavlink.FRAMING_OK or message.sysid != self.target:
            return None
        if message.compid != FCU_COMPONENT:
            return None
        return self.decoder.decode(convert_to_bytes(message))

    def send(self, message):
        raw = message.pack(self.codec)
        self.codec.seq = (self.codec.seq + 1) & 255
        header = message.get_header()
        payload = bytes(raw[10:-2])
        payload += bytes((-len(payload)) % 8)
        self.publisher.publish(Mavlink(framing_status=Mavlink.FRAMING_OK, magic=Mavlink.MAVLINK_V20,
                                       len=header.mlen, seq=header.seq, sysid=header.srcSystem,
                                       compid=header.srcComponent, msgid=header.msgId,
                                       checksum=message.get_crc(), signature=[],
                                       payload64=list(struct.unpack(f'<{len(payload)//8}Q', payload))))

    def command(self, number, *values):
        self.send(ap.MAVLink_command_long_message(
            self.target, FCU_COMPONENT, number, 0, *values, *([0.] * (7-len(values)))))

    def reference(self, monotonic_ns, derivatives_ned, head_ned,
                  head_rate_ned=(0., 0., 0.), head_acc_ned=(0., 0., 0.)):
        values = tuple(value for array in (*derivatives_ned, head_ned, head_rate_ned, head_acc_ned)
                       for value in array)
        if len(values) != 24 or not all(math.isfinite(value) for value in values):
            raise ValueError('invalid OACT reference')
        self.last_usec = max(self.last_usec + 1, monotonic_ns // 1000)
        self.send(OactReference(self.last_usec, values))
        return self.last_usec
