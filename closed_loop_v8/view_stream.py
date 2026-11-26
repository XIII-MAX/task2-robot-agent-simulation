"""Keep camera input and frame delivery independent on the console's loopback socket."""
import json
from select import select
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
        outstanding = set()
        reference = None
        last_activity = monotonic()
        while monotonic() - last_activity < 30:
            # Deliver a few frames before an acknowledgement returns over SSH.
            emit = pending and len(outstanding) < 3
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
                        outstanding.discard(message['ack'])
                    elif 'motion' in message:
                        merge_motion(pending, message['motion'])
            if not pending or len(outstanding) >= 3:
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
            outstanding.add(reference)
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
