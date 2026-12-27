"""Opt-in private IPv4 HTTPS configuration. Absent config means loopback."""
import hashlib
import hmac
import ipaddress
import json
import os
from pathlib import Path
import ssl
import stat

PRIVATE = tuple(ipaddress.ip_network(n) for n in ('10.0.0.0/8', '172.16.0.0/12', '192.168.0.0/16'))
SESSION_SECONDS = 1800


def private_interface(value):
    iface = ipaddress.IPv4Interface(value)
    if iface.network.prefixlen < 16 or not any(iface.network.subnet_of(n) for n in PRIVATE):
        raise ValueError('Utiliser une adresse IPv4 domestique RFC1918 et son sous-réseau (préfixe 16 à 30).')
    if iface.network.prefixlen > 30 or iface.ip in (iface.network.network_address, iface.network.broadcast_address):
        raise ValueError('Adresse hôte invalide.')
    return iface


def password_hash(password, salt):
    return hashlib.scrypt(password.encode('utf-8'), salt=salt, n=32768, r=8, p=1,
                          dklen=32, maxmem=64 * 1024 * 1024)


def owned_private(path):
    info = path.lstat()
    if not stat.S_ISREG(info.st_mode) or info.st_uid != os.getuid() or info.st_mode & 0o077:
        raise ValueError('Fichier de configuration ou clé TLS non privé.')


class LanConfig:
    def __init__(self, address, salt, digest, tls):
        iface = private_interface(address)
        self.host = str(iface.ip)
        self.network = iface.network
        self.salt = salt
        self.digest = digest
        self.tls = tls

    def verify(self, password):
        if type(password) is not str or not 12 <= len(password) <= 128:
            return False
        return hmac.compare_digest(password_hash(password, self.salt), self.digest)

    @classmethod
    def load(cls, directory=None):
        directory = Path(directory) if directory else Path.home() / '.config/qbo_interface/lan'
        path = directory / 'config.json'
        if not os.path.lexists(path):
            return None
        owned_private(path)
        owned_private(directory / 'server.key')
        with path.open() as f:
            config = json.loads(f.read(4096))
        if set(config) != {'address', 'salt', 'password_hash'}:
            raise ValueError('Configuration LAN invalide.')
        salt = bytes.fromhex(config['salt'])
        digest = bytes.fromhex(config['password_hash'])
        if len(salt) != 16 or len(digest) != 32:
            raise ValueError('Authentification LAN invalide.')
        tls = ssl.SSLContext(ssl.PROTOCOL_TLS_SERVER)
        tls.minimum_version = ssl.TLSVersion.TLSv1_2
        tls.load_cert_chain(directory / 'server.crt', directory / 'server.key')
        return cls(config['address'], salt, digest, tls)
