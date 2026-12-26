import struct
import unittest
from canlink.frames import Frame, broadcast, velocity, position, atomic_position, decode

class FrameTests(unittest.TestCase):
    def test_examples(self):
        cases = [(velocity('A',1,300),0x101,'012c010000'),(velocity('A',2,500,2000),0x101,'02f401d007'),(velocity('B',1,200),0x102,'01c8000000'),(velocity('B',2,400,1500),0x102,'029001dc05'),(velocity('B',2,500),0x102,'02f4010000'),(broadcast(),0x100,'00'),(broadcast(1),0x100,'01'),(broadcast(2),0x100,'02'),(position('A',95),0x103,'5f000000'),(position('B',-95),0x104,'a1ffffff')]
        for frame, can_id, payload in cases:
            self.assertEqual(frame, Frame(can_id, bytes.fromhex(payload)))
            self.assertEqual(Frame.unpack(frame.pack()), frame)
            self.assertTrue(decode(frame))
        for mode in (0,3):
            self.assertEqual(decode(Frame(0x101, bytes([mode])))['mode'], mode)
        self.assertEqual(decode(Frame(0x101, bytes.fromhex('012c01')))['speed'],300)
        for target in (-2147483648,2147483647):
            self.assertEqual(decode(position('A',target))['target'],target)
    def test_atomic_position(self):
        frame = atomic_position(95, -95)
        self.assertEqual(frame, Frame(0x105, bytes.fromhex('5f000000a1ffffff')))
        self.assertEqual(decode(Frame.unpack(frame.pack())),
                         {'type': 'atomic_position', 'target_a': 95, 'target_b': -95})
        for value in (-2147483648, 2147483647):
            self.assertEqual(decode(atomic_position(value, value))['target_a'], value)
        for value in (True, 2147483648, -2147483649):
            with self.assertRaises(ValueError): atomic_position(value, 0)
        for size in range(8):
            with self.assertRaises(ValueError): decode(Frame(0x105, bytes(size)))

    def test_invalid(self):
        for can_id in (-1,0x800,0x80000000,0x40000000,0x20000000,True):
            with self.assertRaises(ValueError): Frame(can_id,b'')
        for raw in (b'',bytes(15),struct.pack('=IB3x8s',0x101,9,b''),struct.pack('=IB3x8s',0x80000001,0,b'')):
            with self.assertRaises(ValueError): Frame.unpack(raw)
        for func,args in [(Frame,(0,bytes(9))),(Frame,(0,'abc')),(broadcast,(3,)),(velocity,('C',1,1)),(velocity,('A',4,1)),(velocity,('A',1,1001)),(velocity,('A',1,1,65536)),(position,('A',2147483648))]:
            with self.assertRaises(ValueError): func(*args)
        for frame in (Frame(0x100,b''),Frame(0x100,b'\x03'),Frame(0x101,b'\x01'),Frame(0x101,b'\x00\x00'),Frame(0x101,b'\x04\x00\x00'),Frame(0x101,b'\x01\xe9\x03'),Frame(0x103,b'\x00'),Frame(0x105,b'')):
            with self.assertRaises(ValueError): decode(frame)
    def test_immutable_layout(self):
        data=bytearray([1]); frame=Frame(0x100,data); data[0]=2
        self.assertEqual(frame.data,b'\x01')
        with self.assertRaises(AttributeError): frame.data=b''
        self.assertEqual(frame.pack(),struct.pack('=IB3x8s',0x100,1,b'\x01'))
