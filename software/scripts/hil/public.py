"""What a run may publish: never which board or which network it was.

The evidence of a run is an artifact of a public repository, and the console is
its public job log. Both name a unit by its variant. A board's factory MAC, the
Bluetooth address next to it, its factory ID and the bench network's addresses
stay on the rig.
"""
import ipaddress
import re
import subprocess

ADDRESS = '[address]'
FACTORY_ID = '[id]'
# The address a firmware reports instead of its own (RFC 5737, never a real host).
STATION = '192.0.2.1'
# Six pairs joined by colons or dashes, as esptool, NimBLE and Windows print them.
_MAC = re.compile(r'(?<![0-9A-Za-z:-])[0-9A-Fa-f]{2}([:-])(?:[0-9A-Fa-f]{2}\1){4}[0-9A-Fa-f]{2}(?![0-9A-Za-z:-])')
_IPV4 = re.compile(r'(?<![0-9A-Za-z.])(?:[0-9]{1,3}\.){3}[0-9]{1,3}(?![0-9A-Za-z.]*[0-9A-Za-z])')


def _ipv4(match):
    try:
        address = ipaddress.IPv4Address(match[0])
    except ValueError:
        return match[0]
    # "No address" says something about a run; which address does not.
    none = address.is_unspecified or address.is_loopback or address.is_link_local or address.is_multicast
    return match[0] if none or match[0] == '255.255.255.255' else STATION


def public(text):
    """The text without a hardware address, and with no other local address than the stand-in."""
    return _IPV4.sub(_ipv4, _MAC.sub(ADDRESS, text))


def public_error(error):
    """An error's text. Python quotes the whole command of a program that failed or hung: its
    ports, folders and camera names say nothing about the run, so only the program is named."""
    if isinstance(error, (subprocess.CalledProcessError, subprocess.TimeoutExpired)):
        command = [str(part) for part in (error.cmd if isinstance(error.cmd, (list, tuple)) else [error.cmd])]
        program = command[command.index('-m') + 1] if '-m' in command[:-1] else re.split(r'[\\/]', command[0])[-1]
        return (f'{program} did not finish within {error.timeout:g} s' if isinstance(error, subprocess.TimeoutExpired)
                else f'{program} ended with code {error.returncode}')
    return public(str(error))


def public_record(record):
    """A health record as the logs keep it. The monitor has already compared the identity it named."""
    kept = dict(record)
    if 'device_id' in kept:
        kept['device_id'] = ADDRESS
    # 'none', 'foreign' and 'unreadable' are states of the chip, not an ID.
    if '-' in str(kept.get('factory_id', '')):
        kept['factory_id'] = FACTORY_ID
    return kept


def public_result(result):
    """A device's result as the evidence keeps it: the variant names the unit."""
    kept = {key: value for key, value in result.items() if key != 'device_id'}
    if isinstance(kept.get('play'), dict):
        kept['play'] = {key: value for key, value in kept['play'].items() if key != 'address'}
    return kept
