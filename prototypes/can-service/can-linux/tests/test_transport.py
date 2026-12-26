import unittest
from unittest import mock
from canlink.frames import broadcast
from canlink.transport import MockTransport, SocketCanTransport

class TransportTests(unittest.TestCase):
    def test_mock(self):
        frame=broadcast()
        with MockTransport(clock=lambda:12.5) as transport:
            transport.send(frame)
            self.assertEqual(transport.frames,[frame])
            self.assertEqual(transport.events,[(12.5,frame)])
        self.assertTrue(transport.closed)
        transport.close()
        with self.assertRaises(RuntimeError): transport.send(frame)
    def test_non_linux(self):
        with mock.patch('canlink.transport.sys.platform','win32'):
            with self.assertRaisesRegex(RuntimeError,'Linux'): SocketCanTransport()
    def test_socket_lifecycle(self):
        sock=mock.Mock(); sock.send.return_value=16
        with mock.patch('canlink.transport.sys.platform','linux'), mock.patch('canlink.transport.socket.AF_CAN',29,create=True), mock.patch('canlink.transport.socket.CAN_RAW',1,create=True), mock.patch('canlink.transport.socket.socket',return_value=sock):
            with SocketCanTransport('can0',0.5) as transport:
                transport.send(broadcast())
                sock.send.assert_called_once_with(broadcast().pack())
                sock.send.return_value=15
                with self.assertRaises(OSError): transport.send(broadcast())
            sock.bind.assert_called_once_with(('can0',))
            sock.settimeout.assert_called_once_with(0.5)
            sock.close.assert_called_once_with()
            with self.assertRaises(RuntimeError): transport.send(broadcast())
    def test_init_failure(self):
        for method in ('bind','settimeout'):
            sock=mock.Mock(); getattr(sock,method).side_effect=OSError('failure')
            with mock.patch('canlink.transport.sys.platform','linux'), mock.patch('canlink.transport.socket.AF_CAN',29,create=True), mock.patch('canlink.transport.socket.CAN_RAW',1,create=True), mock.patch('canlink.transport.socket.socket',return_value=sock):
                with self.assertRaises(OSError): SocketCanTransport()
            sock.close.assert_called_once_with()
