"""Rotas de login, cadastro e logout da interface web do Zênite.

Páginas e rotas:
  GET  /login         página com as abas "Entrar" e "Criar conta"
  POST /api/cadastro  {nome, email, senha}  -> cria a conta e já loga
  POST /api/login     {email, senha}        -> loga
  POST /api/logout                          -> desloga

O login vira um cookie HttpOnly (o JavaScript da página não consegue ler).
O WebSocket do navegador leva esse cookie junto, e é assim que o servidor
sabe quem está conectado (ver user_from_cookies, usada no server.py).
"""

import re                                   # validação simples do e-mail

from fastapi import APIRouter, Request
from fastapi.responses import HTMLResponse, JSONResponse, RedirectResponse

from . import db

COOKIE = 'zenite_session'                   # nome do cookie de sessão
MIN_SENHA = 6                               # tamanho mínimo da senha
EMAIL_RE = re.compile(r'^[^@\s]+@[^@\s]+\.[^@\s]+$')   # algo@dominio.ext


def user_from_cookies(cookies) -> dict | None:
    """Usuário logado a partir dos cookies de uma requisição ou WebSocket."""
    return db.user_from_session(cookies.get(COOKIE))


def build_router(templates) -> APIRouter:
    """Monta o roteador. `templates` é o Jinja2Templates do server.py."""
    router = APIRouter()

    def erro(msg: str, status: int = 400) -> JSONResponse:
        """Resposta padrão de erro, mostrada na tela de login."""
        return JSONResponse({'ok': False, 'erro': msg}, status_code=status)

    def logado(user_id: int, nome: str) -> JSONResponse:
        """Resposta de sucesso já com o cookie de sessão."""
        resp = JSONResponse({'ok': True, 'nome': nome})
        resp.set_cookie(COOKIE, db.create_session(user_id),
                        max_age=db.SESSAO_DURACAO_S,    # validade do cookie
                        httponly=True,                  # JS não lê o cookie
                        samesite='lax')                 # não vai em requisições de outros sites
        return resp

    async def ler_json(request: Request) -> dict | None:
        """Lê o corpo JSON; devolve None se vier inválido."""
        try:
            dados = await request.json()
        except Exception:
            return None
        return dados if isinstance(dados, dict) else None

    @router.get('/login', response_class=HTMLResponse)
    async def pagina_login(request: Request):
        if user_from_cookies(request.cookies):              # já logado: vai para o app
            return RedirectResponse('/', status_code=303)
        return templates.TemplateResponse(request, 'login.html')

    @router.post('/api/cadastro')
    async def cadastro(request: Request):
        dados = await ler_json(request)
        if dados is None:
            return erro('Requisição inválida.')
        nome = str(dados.get('nome', '')).strip()           # tira espaços das pontas
        email = str(dados.get('email', '')).strip().lower() # e-mail sempre minúsculo
        senha = str(dados.get('senha', ''))
        if not 2 <= len(nome) <= 60:
            return erro('Informe um nome com 2 a 60 caracteres.')
        if not EMAIL_RE.match(email):
            return erro('E-mail inválido.')
        if not MIN_SENHA <= len(senha) <= 128:
            return erro(f'A senha precisa ter de {MIN_SENHA} a 128 caracteres.')
        try:
            user_id = db.create_user(nome, email, senha)
        except ValueError as e:                             # e-mail repetido
            return erro(str(e), 409)
        return logado(user_id, nome)

    @router.post('/api/login')
    async def login(request: Request):
        dados = await ler_json(request)
        if dados is None:
            return erro('Requisição inválida.')
        email = str(dados.get('email', '')).strip().lower()
        senha = str(dados.get('senha', ''))
        user = db.authenticate(email, senha)
        if user is None:
            return erro('E-mail ou senha incorretos.', 401)
        return logado(user['id'], user['nome'])

    @router.post('/api/logout')
    async def logout(request: Request):
        db.delete_session(request.cookies.get(COOKIE))      # apaga a sessão no banco
        resp = JSONResponse({'ok': True})
        resp.delete_cookie(COOKIE)                          # e o cookie no navegador
        return resp

    return router
