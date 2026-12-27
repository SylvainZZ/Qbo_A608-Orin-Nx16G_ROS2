#!/usr/bin/env python3
"""One-time private LAN HTTPS/password setup; no system services changed."""
import argparse
import getpass
import json
import os
from pathlib import Path
import secrets
import shutil
import subprocess
import tempfile

from qbo_interface.network import private_interface, password_hash


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('address', help='Qbo IPv4/prefix (e.g. 192.168.1.50/24)')
    args = parser.parse_args()
    iface = private_interface(args.address)
    # User chooses the exact interface; require the address to exist on Qbo.
    output = subprocess.check_output(['ip', '-j', '-4', 'address', 'show'], text=True)
    addresses = {f"{a['local']}/{a['prefixlen']}" for it in json.loads(output)
                 for a in it.get('addr_info', []) if a.get('family') == 'inet'}
    if str(iface) not in addresses:
        parser.error('Adresse/prefixe non trouvé sur ce robot.')
    parent = Path.home() / '.config/qbo_interface'
    parent.mkdir(parents=True, mode=0o700, exist_ok=True)
    if parent.stat().st_uid != os.getuid() or parent.stat().st_mode & 0o077:
        parser.error('Répertoire de configuration non privé (mode 700 requis).')
    target = parent / 'lan'
    if os.path.lexists(target):
        parser.error('Configuration LAN existante : ne pas écraser. Voir README pour désactivation.')
    password = getpass.getpass('Mot de passe Qbo (12 caractères minimum) : ')
    if not 12 <= len(password) <= 128 or password != getpass.getpass('Confirmer : '):
        parser.error('Mot de passe trop court, trop long ou confirmation différente.')
    salt = secrets.token_bytes(16)
    digest = password_hash(password, salt)
    del password
    os.umask(0o077)
    temp = Path(tempfile.mkdtemp(prefix='.lan-', dir=parent))

    def openssl(*args):
        subprocess.run(['openssl', *args], cwd=temp, check=True, stdout=subprocess.DEVNULL,
                       stderr=subprocess.DEVNULL)

    try:
        # Dedicated local CA, its private key is destroyed after signing.
        openssl('req', '-x509', '-newkey', 'rsa:3072', '-nodes', '-days', '825',
                '-subj', '/CN=Qbo local interface CA', '-keyout', 'ca.key', '-out', 'ca.crt',
                '-addext', 'basicConstraints=critical,CA:TRUE,pathlen:0',
                '-addext', 'keyUsage=critical,keyCertSign,cRLSign')
        openssl('req', '-newkey', 'rsa:2048', '-nodes', '-keyout', 'server.key',
                '-out', 'server.csr', '-subj', f'/CN={iface.ip}')
        (temp / 'ext.cnf').write_text(f'subjectAltName=IP:{iface.ip}\nbasicConstraints=critical,CA:FALSE\n'
                                     'keyUsage=critical,digitalSignature,keyEncipherment\nextendedKeyUsage=serverAuth\n')
        openssl('x509', '-req', '-in', 'server.csr', '-CA', 'ca.crt', '-CAkey', 'ca.key',
                '-CAcreateserial', '-out', 'server.crt', '-days', '365', '-sha256', '-extfile', 'ext.cnf')
        for name in ('ca.key', 'server.csr', 'ext.cnf'):
            (temp / name).unlink()
        # OpenSSL versions may use a random serial without creating a .srl.
        # Only the optional serial file may be absent; CA key cleanup is mandatory.
        (temp / 'ca.srl').unlink(missing_ok=True)
        (temp / 'config.json').write_text(json.dumps({'address': str(iface), 'salt': salt.hex(),
                                                      'password_hash': digest.hex()}) + '\n')
        os.rename(temp, target)
    finally:
        if temp.exists():
            shutil.rmtree(temp)
    print(f'HTTPS configuré : https://{iface.ip}:8080')
    print(f'Certificat public à transférer et vérifier : {target / "ca.crt"}')
    print('Relancer qbo_interface ; ne pas oublier de vérifier le certificat côté PC.')


if __name__ == '__main__':
    main()
