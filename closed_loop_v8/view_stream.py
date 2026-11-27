"""Keep camera input and frame delivery independent on the console's loopback socket."""
import json
from math import ceil
from select import select
from socket import IPPROTO_TCP, TCP_NODELAY
import struct
from time import monotonic


def merge_motion(pending, command):
    for key in ('orbit', 'pan'):
        if key in command:
            x, y = command[key]
            dx, dy = pending.get(key, (0, 0))
            pending[key] = [x + dx, y + dy]
    if 'zoom' in command:
        pending['zoom'] = pending.get('zoom', 1) * command['zoom']
    quality = command.get('quality', 'detail')
    if quality not in ('preview', 'detail'):
        raise ValueError('unknown camera quality')
    pending['quality'] = quality


def serve_view_stream(handler, view):
    from websockets.datastructures import Headers
    from websockets.frames import Opcode
    from websockets.http11 import Request
    from websockets.server import ServerProtocol

    protocol = ServerProtocol(origins=['http://' + handler.headers['Host']], max_size=2048)
    request = Request('/api/view/stream', Headers(handler.headers.items()))
    protocol.receive_data(request.serialize())
    events = protocol.events_received()
    if not events:
        return handler.respond(400, {'error': '无效的连续视角连接'})
    response = protocol.accept(events[0])
    handler.close_connection = True
    socket = handler.connection
    socket.settimeout(3)
    socket.setsockopt(IPPROTO_TCP, TCP_NODELAY, 1)

    def flush():
        for chunk in protocol.data_to_send():
            if chunk:
                socket.sendall(chunk)

    try:
        protocol.send_response(response)
        flush()
        if response.status_code != 101:
            return
        pending = {}
        outstanding = {}
        outstanding_bytes = 0
        ack_delay = .075
        reference = None
        last_activity = monotonic()
        def can_render():
            if not pending:
                return False
            window = max(3, min(7, ceil(ack_delay / .033) + 1))
            oldest = next(iter(outstanding.values()), None)
            return (len(outstanding) < window and outstanding_bytes < 192 * 1024
                    and (oldest is None or monotonic() - oldest[0] < .24))

        while monotonic() - last_activity < 30:
            emit = can_render()
            ready, _, _ = select([socket], [], [], 0.015 if emit else 1)
            if ready:
                data = socket.recv(32768)
                if not data:
                    return
                protocol.receive_data(data)
                flush()
                for event in protocol.events_received():
                    if event.opcode == Opcode.CLOSE:
                        return
                    if event.opcode != Opcode.TEXT or not event.fin:
                        continue
                    last_activity = monotonic()
                    message = json.loads(event.data)
                    if 'ack' in message:
                        acknowledged = outstanding.pop(message['ack'], None)
                        if acknowledged:
                            sent, size = acknowledged
                            outstanding_bytes -= size
                            ack_delay = .8 * ack_delay + .2 * min(.4, last_activity - sent)
                    elif 'motion' in message:
                        merge_motion(pending, message['motion'])
            if not can_render():
                continue
            try:
                payload = view({**pending, 'transport': 'h264', 'reference': reference})
            except ValueError as error:
                if str(error) == '相机正在渲染，请稍候':
                    continue
                raise
            if not isinstance(payload, bytes):
                protocol.send_close(1011, 'H.264 unavailable')
                flush()
                return
            end = 4 + struct.unpack_from('!I', payload)[0]
            reference = json.loads(payload[4:end])['frame_id']
            outstanding[reference] = (monotonic(), len(payload))
            outstanding_bytes += len(payload)
            pending.clear()
            protocol.send_binary(payload)
            flush()
        protocol.send_close(1000)
        flush()
    except OSError:
        return
    except (KeyError, ValueError, TypeError, RuntimeError, OverflowError):
        protocol.send_close(1008, 'invalid camera command')
        try:
            flush()
        except OSError:
            pass
