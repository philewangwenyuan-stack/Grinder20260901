"""Separate receive polling from bounded writes on a nonblocking TCP socket."""
import select
import socket
import ssl
from contextlib import nullcontext
import time


def recv_poll(peer, size, poll_sec=0.1, tls_lock=None):
    try:
        with tls_lock or nullcontext():
            pending = bool(tls_lock and peer.pending())
        if not pending:
            readable, _, _ = select.select([peer], [], [], poll_sec)
            if not readable:
                return None
        with tls_lock or nullcontext():
            return peer.recv(size)
    except ssl.SSLWantWriteError:
        select.select([], [peer], [], poll_sec)
        return None
    except (BlockingIOError, InterruptedError, ssl.SSLWantReadError):
        return None
    except ValueError as error:
        raise ConnectionError("socket closed while receiving") from error


def send_with_deadline(peer, payload, timeout_sec, is_open, tls_lock=None):
    deadline = time.monotonic() + timeout_sec
    remaining = memoryview(payload)
    wait_for_read = False
    while remaining:
        if not is_open():
            raise ConnectionError("SL-LinkA session closed")
        wait = deadline - time.monotonic()
        if wait <= 0:
            raise socket.timeout("SL-LinkA send deadline exceeded")
        try:
            if wait_for_read:
                readable, _, _ = select.select([peer], [], [], min(wait, 0.1))
                if not readable:
                    continue
            else:
                _, writable, _ = select.select([], [peer], [], min(wait, 0.1))
                if not writable:
                    continue
            with tls_lock or nullcontext():
                count = peer.send(remaining)
            wait_for_read = False
            if count == 0:
                raise ConnectionError("socket closed while sending")
            remaining = remaining[count:]
        except ssl.SSLWantReadError:
            wait_for_read = True
        except (BlockingIOError, InterruptedError, ssl.SSLWantWriteError):
            wait_for_read = False
        except ValueError as error:
            raise ConnectionError("socket closed while sending") from error
