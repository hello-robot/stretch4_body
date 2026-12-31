#!/usr/bin/env python3
"""Manage the keys that authenticate remote clients to the Stretch Body Server."""

import argparse
import socket
import sys

from stretch4_body.core import server_auth as sa

DESCRIPTION = f"""Manage keys for authenticated, encrypted remote connections to the Stretch Body Server.

Keys are kept in {sa.default_auth_dir()}. Secret keys never leave the machine that made them;
only public keys are copied between machines.

{sa.server_setup_instructions()}
"""


def _q(key: bytes) -> str:
    # Z85 keys contain shell metacharacters ($ # & ! ...) but never a single quote
    return f"'{key.decode()}'"


def cmd_server_init(args):
    existing = sa.server_public_key()
    if existing is not None and args.force:
        print("Replacing this robot's server key. Every remote machine must pin the new key with "
              f"`{sa.AUTH_TOOL} trust <robot_ip> '<new_key>' --force`.\n")
    key = sa.generate_server_keypair(overwrite=args.force)
    print(f"Robot server public key:\n\n    {key.decode()}\n")
    print("On each remote machine, pin it with:\n")
    print(f"    {sa.AUTH_TOOL} trust <robot_ip> {_q(key)}\n")
    print("Set `enable_network_auth: True` under robot: server: in stretch_user_params.yaml, "
          "authorize clients, then run `stretch_body_server --restart`.")


def cmd_server_key(args):
    key = sa.server_public_key()
    if key is None:
        raise sa.AuthError(f"This machine has no server key. Run `{sa.AUTH_TOOL} server-init` first.")
    print(key.decode())


def cmd_authorize(args):
    path = sa.authorize_client(args.name, args.public_key, overwrite=args.force)
    print(f"Authorized {args.name!r} ({path}). Run `stretch_body_server --restart` for it to take effect.")


def cmd_revoke(args):
    if sa.revoke_client(args.name):
        print(f"Revoked {args.name!r}. Run `stretch_body_server --restart` for it to take effect.")
    else:
        raise sa.AuthError(f"No authorized client named {args.name!r}. See `{sa.AUTH_TOOL} list`.")


def cmd_client_init(args):
    key = sa.generate_client_keypair(overwrite=args.force)
    name = args.name or socket.gethostname()
    print(f"This machine's client public key:\n\n    {key.decode()}\n")
    print("On the robot, authorize it with:\n")
    print(f"    {sa.AUTH_TOOL} authorize {name} {_q(key)}")
    print("    stretch_body_server --restart\n")
    print(f"Then pin the robot's key here with `{sa.AUTH_TOOL} trust <robot_ip> '<robot_server_public_key>'`.")


def cmd_trust(args):
    path = sa.trust_server(args.host, args.public_key, overwrite=args.force)
    print(f"Pinned the server key for {args.host} ({path}).")
    print(f"RobotClient(ip_address='{args.host}') will now always connect to it with authentication.")
    if sa.client_public_key() is None:
        print(f"\nThis machine has no client key yet: run `{sa.AUTH_TOOL} client-init`.")


def cmd_untrust(args):
    if sa.forget_server(args.host):
        print(f"Removed the pinned server key for {args.host}. Connections to it will no longer be authenticated.")
    else:
        raise sa.AuthError(f"No server key is pinned for {args.host}.")


def cmd_list(args):
    print(f"Key folder: {sa.default_auth_dir()}\n")
    server = sa.server_public_key()
    print(f"Server key (this robot):  {server.decode() if server else '(none)'}")
    clients = sa.list_authorized_clients()
    print(f"Authorized clients ({len(clients)}):")
    for name, key in clients.items():
        print(f"    {name:<24} {key.decode()}")
    client = sa.client_public_key()
    print(f"\nClient key (this machine): {client.decode() if client else '(none)'}")
    servers = sa.list_known_servers()
    print(f"Pinned robot keys ({len(servers)}):")
    for host, key in servers.items():
        print(f"    {host:<24} {key.decode()}")


def main(argv=None):
    parser = argparse.ArgumentParser(prog=sa.AUTH_TOOL, description=DESCRIPTION,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = parser.add_subparsers(dest="command", required=True)

    p = sub.add_parser("server-init", help="(robot) create this robot's server keypair")
    p.add_argument("--force", action="store_true", help="replace an existing key; every client must re-pin it")
    p.set_defaults(func=cmd_server_init)

    p = sub.add_parser("server-key", help="(robot) print this robot's server public key")
    p.set_defaults(func=cmd_server_key)

    p = sub.add_parser("authorize", help="(robot) allow a client public key to connect")
    p.add_argument("name", help="a label for the client machine, e.g. its hostname")
    p.add_argument("public_key", help="the 40-character key printed by client-init on that machine; keep it in single quotes")
    p.add_argument("--force", action="store_true", help="replace an existing client with the same name")
    p.set_defaults(func=cmd_authorize)

    p = sub.add_parser("revoke", help="(robot) remove an authorized client")
    p.add_argument("name")
    p.set_defaults(func=cmd_revoke)

    p = sub.add_parser("client-init", help="(remote machine) create this machine's client keypair")
    p.add_argument("--name", help="name to suggest for the authorize command (default: this hostname)")
    p.add_argument("--force", action="store_true", help="replace an existing key; it must be re-authorized on every robot")
    p.set_defaults(func=cmd_client_init)

    p = sub.add_parser("trust", help="(remote machine) pin a robot's server public key")
    p.add_argument("host", help="the robot's address, exactly as passed to RobotClient(ip_address=...)")
    p.add_argument("public_key", help="the key printed by `server-key` on the robot; keep it in single quotes")
    p.add_argument("--force", action="store_true", help="replace a different key already pinned for this host")
    p.set_defaults(func=cmd_trust)

    p = sub.add_parser("untrust", help="(remote machine) remove a robot's pinned key")
    p.add_argument("host")
    p.set_defaults(func=cmd_untrust)

    p = sub.add_parser("list", help="show this machine's keys, authorized clients and pinned robots")
    p.set_defaults(func=cmd_list)

    args = parser.parse_args(argv)
    try:
        args.func(args)
    except sa.AuthError as e:
        print(f"Error: {e}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
