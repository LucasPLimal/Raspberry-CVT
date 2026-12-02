"""
Banco de dados de usuários do Zênite (MySQL).

Tabelas:
  * usuarios : contas dos usuários (senha armazenada como hash);
  * sessoes  : sessões ativas (somente hash do token);
  * missoes  : missões dos robôs.

Configuração por variáveis de ambiente:
  ZENITE_DB_HOST
  ZENITE_DB_PORT
  ZENITE_DB_USER
  ZENITE_DB_PASSWORD
  ZENITE_DB

"""

import hashlib
import hmac
import os
import secrets
import time

import mysql.connector
from mysql.connector import IntegrityError
from contextlib import closing
from typing import Optional


# ---------------------------------------------------------------------- #
# Configurações do banco
# ---------------------------------------------------------------------- #

DB_CONFIG = {
    'host': os.environ.get('ZENITE_DB_HOST', 'localhost'),
    'port': int(os.environ.get('ZENITE_DB_PORT', 3306)),
    'user': os.environ.get('ZENITE_DB_USER', 'zenite'),
    'password': os.environ.get('ZENITE_DB_PASSWORD', 'sua_senha'), #a senha é: "sua_senha" kkkkk
    'database': os.environ.get('ZENITE_DB', 'zenite'),
    'charset': 'utf8mb4',
    'use_unicode': True
}

# Duração da sessão: 7 dias.
SESSAO_DURACAO_S = 7 * 24 * 3600

# Parâmetros do scrypt.
_SCRYPT = dict(n=2 ** 14, r=8, p=1, dklen=32)


# ---------------------------------------------------------------------- #
# Estrutura das tabelas
# ---------------------------------------------------------------------- #

SCHEMA = [
    """
    CREATE TABLE IF NOT EXISTS usuarios (
        id          INT AUTO_INCREMENT PRIMARY KEY,
        nome        VARCHAR(150) NOT NULL,
        email       VARCHAR(255) NOT NULL UNIQUE,
        senha_hash  VARCHAR(255) NOT NULL,
        criado_em   TIMESTAMP DEFAULT CURRENT_TIMESTAMP
    ) ENGINE=InnoDB DEFAULT CHARSET=utf8mb4
    """,

    """
    CREATE TABLE IF NOT EXISTS sessoes (
        token_hash  CHAR(64) PRIMARY KEY,
        usuario_id  INT NOT NULL,
        expira_em   BIGINT NOT NULL,

        FOREIGN KEY (usuario_id)
            REFERENCES usuarios(id)
            ON DELETE CASCADE
    ) ENGINE=InnoDB DEFAULT CHARSET=utf8mb4
    """,

    """
    CREATE TABLE IF NOT EXISTS missoes (
        id          INT AUTO_INCREMENT PRIMARY KEY,
        usuario_id  INT NOT NULL,
        robo_id     INT NOT NULL,
        inicio      DATETIME,
        fim         DATETIME,
        destino_x   DOUBLE,
        destino_y   DOUBLE,
        chegou      TINYINT,
        erro_final  DOUBLE,

        FOREIGN KEY (usuario_id)
            REFERENCES usuarios(id)
    ) ENGINE=InnoDB DEFAULT CHARSET=utf8mb4
    """
]


def _conectar():
    """Abre uma nova conexão com o servidor MySQL."""
    return mysql.connector.connect(**DB_CONFIG)


def init_db() -> None:
    """Cria as tabelas, caso ainda não existam."""

    with closing(_conectar()) as conn:
        with closing(conn.cursor()) as cursor:
            for tabela in SCHEMA:
                cursor.execute(tabela)

        conn.commit()


# ---------------------------------------------------------------------- #
# Senhas
# ---------------------------------------------------------------------- #

def hash_senha(senha: str) -> str:
    """Gera o hash da senha utilizando scrypt e um sal aleatório."""

    sal = secrets.token_bytes(16)

    h = hashlib.scrypt(
        senha.encode('utf-8'),
        salt=sal,
        **_SCRYPT
    )

    return f'scrypt${sal.hex()}${h.hex()}'


def verificar_senha(senha: str, guardado: str) -> bool:
    """Confere a senha digitada com o hash armazenado."""

    try:
        _, sal_hex, h_hex = guardado.split('$')
        sal = bytes.fromhex(sal_hex)
        esperado = bytes.fromhex(h_hex)

    except ValueError:
        return False

    h = hashlib.scrypt(
        senha.encode('utf-8'),
        salt=sal,
        **_SCRYPT
    )

    return hmac.compare_digest(h, esperado)


# ---------------------------------------------------------------------- #
# Usuários
# ---------------------------------------------------------------------- #

def create_user(nome: str, email: str, senha: str) -> int:
    """Cadastra um usuário e devolve seu ID."""

    try:
        with closing(_conectar()) as conn:
            with closing(conn.cursor()) as cursor:

                cursor.execute(
                    """
                    INSERT INTO usuarios (nome, email, senha_hash)
                    VALUES (%s, %s, %s)
                    """,
                    (nome, email, hash_senha(senha))
                )

                usuario_id = cursor.lastrowid

            conn.commit()

        return int(usuario_id)

    except IntegrityError:
        raise ValueError('Este e-mail já está cadastrado.')


def authenticate(email: str, senha: str) -> Optional[dict]:
    """Autentica o usuário e devolve seus dados."""

    with closing(_conectar()) as conn:
        with closing(conn.cursor(dictionary=True)) as cursor:

            cursor.execute(
                """
                SELECT id, nome, email, senha_hash
                FROM usuarios
                WHERE email = %s
                """,
                (email,)
            )

            row = cursor.fetchone()

    if row is None or not verificar_senha(senha, row['senha_hash']):
        return None

    return {
        'id': row['id'],
        'nome': row['nome'],
        'email': row['email']
    }


# ---------------------------------------------------------------------- #
# Sessões (login)
# ---------------------------------------------------------------------- #

def _hash_token(token: str) -> str:
    """Gera SHA-256 do token da sessão."""

    return hashlib.sha256(
        token.encode('utf-8')
    ).hexdigest()


def create_session(usuario_id: int) -> str:
    """Cria uma sessão e devolve o token para o cookie."""

    token = secrets.token_urlsafe(32)
    agora = int(time.time())

    with closing(_conectar()) as conn:
        with closing(conn.cursor()) as cursor:

            # Remove sessões expiradas.
            cursor.execute(
                'DELETE FROM sessoes WHERE expira_em < %s',
                (agora,)
            )

            # Registra a nova sessão.
            cursor.execute(
                """
                INSERT INTO sessoes
                    (token_hash, usuario_id, expira_em)
                VALUES (%s, %s, %s)
                """,
                (
                    _hash_token(token),
                    usuario_id,
                    agora + SESSAO_DURACAO_S
                )
            )

        conn.commit()

    return token


def user_from_session(token: Optional[str]) -> Optional[dict]:
    """Identifica o usuário a partir do token da sessão."""

    if not token:
        return None

    with closing(_conectar()) as conn:
        with closing(conn.cursor(dictionary=True)) as cursor:

            cursor.execute(
                """
                SELECT u.id, u.nome, u.email
                FROM sessoes s
                JOIN usuarios u ON u.id = s.usuario_id
                WHERE s.token_hash = %s
                  AND s.expira_em > %s
                """,
                (
                    _hash_token(token),
                    int(time.time())
                )
            )

            row = cursor.fetchone()

    return dict(row) if row else None


def delete_session(token: Optional[str]) -> None:
    """Encerra a sessão do usuário (logout)."""

    if not token:
        return

    with closing(_conectar()) as conn:
        with closing(conn.cursor()) as cursor:

            cursor.execute(
                'DELETE FROM sessoes WHERE token_hash = %s',
                (_hash_token(token),)
            )

        conn.commit()