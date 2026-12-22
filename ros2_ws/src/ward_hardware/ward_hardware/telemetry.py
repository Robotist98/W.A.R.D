import struct


def decode(frame):
    identifier, length, payload = struct.unpack('=IB3x8s', frame)
    if identifier != 0x602 or length != 8:
        return None
    x, y, power, xm, ym, flags = struct.unpack('>hhBBBB', payload)
    return dict(x_speed=x, y_speed=y, power=power, x_mode=xm, y_mode=ym,
                y_homing=bool(flags & 1))
