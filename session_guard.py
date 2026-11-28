"""Identify retained QEMU sessions without trusting a reusable process ID."""
import json
import os
import socket


def session_is_live(session):
    """Return false for stale sessions; raise OSError if status is unknown."""
    path = session.get('qmp_socket')
    if path:
        with socket.socket(socket.AF_UNIX, socket.SOCK_STREAM) as connection:
            connection.settimeout(2)
            try:
                connection.connect(path)
            except (FileNotFoundError, ConnectionRefusedError):
                return False
            with connection.makefile('rb') as stream:
                greeting = stream.readline(65536)
            try:
                valid = 'QMP' in json.loads(greeting)
            except (ValueError, TypeError):
                valid = False
            if not valid:
                raise OSError('The saved socket did not identify itself as QEMU QMP')
            return True
    # Older records without a control socket cannot be identified more precisely.
    if session.get('pid'):
        try:
            os.kill(session['pid'], 0)
        except ProcessLookupError:
            return False
        return True
    return False
