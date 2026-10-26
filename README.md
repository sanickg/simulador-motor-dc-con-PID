# Simulador de motor DC con control PID

Proyecto en equipo para simular un motor de corriente directa (DC) y controlarlo con un PID, usando **Python**.

Esta guía está pensada para gente que **nunca ha programado**. Síganla en orden y sin saltarse pasos.

---

## Índice

1. [Instalar lo necesario (una sola vez)](#1-instalar-lo-necesario-una-sola-vez)
2. [Crear cuenta de GitHub y entrar al repo](#2-crear-cuenta-de-github-y-entrar-al-repo)
3. [Configurar Git (una sola vez)](#3-configurar-git-una-sola-vez)
4. [Descargar el proyecto](#4-descargar-el-proyecto)
5. [Preparar el entorno de Python](#5-preparar-el-entorno-de-python)
6. [Correr el programa](#6-correr-el-programa)
7. [Trabajo del día a día: traer y subir cambios](#7-trabajo-del-día-a-día-traer-y-subir-cambios)
8. [Instalar una librería nueva](#8-instalar-una-librería-nueva)
9. [Problemas comunes](#9-problemas-comunes)
10. [Chuleta rápida de comandos](#10-chuleta-rápida-de-comandos)

---

## Antes de empezar: ¿qué es una "terminal"?

Es una ventana donde se escriben comandos. En Windows:

- Abre el menú Inicio, escribe **PowerShell** y ábrelo.
- O dentro de una carpeta, clic derecho en un espacio vacío → **"Abrir en Terminal"**.

Cada vez que veas un bloque de código como este:

```powershell
python --version
```

significa: **escríbelo en la terminal y presiona Enter**.

---

## 1. Instalar lo necesario (una sola vez)

### 1.1 Python

1. Entra a <https://www.python.org/downloads/> y descarga la última versión para Windows.
2. Abre el instalador.
3. **MUY IMPORTANTE:** en la primera pantalla, marca la casilla **"Add python.exe to PATH"** (abajo).
4. Da clic en **"Install Now"**.
5. Para comprobar, abre una terminal nueva y escribe:

```powershell
python --version
```

Debe responder algo como `Python 3.13.x`. Si dice que no se reconoce el comando, ve a [Problemas comunes](#9-problemas-comunes).

### 1.2 Git

Git es el programa que sincroniza el código entre todos.

1. Descarga desde <https://git-scm.com/download/win> (el "64-bit Git for Windows Setup").
2. Instálalo dando **Next** a todo (las opciones por defecto están bien).
3. Comprueba en una terminal **nueva**:

```powershell
git --version
```

### 1.3 Editor de código (recomendado)

Instala **Visual Studio Code**: <https://code.visualstudio.com/>. Es donde van a escribir y leer el código. Cuando lo abras, instala la extensión **"Python"** (icono de cuadritos a la izquierda).

---

## 2. Crear cuenta de GitHub y entrar al repo

1. Crea una cuenta gratis en <https://github.com/signup>.
2. Pásale tu **usuario de GitHub** al dueño del repo (sanickg).
3. Él te agregará como colaborador y te llegará una **invitación por correo**. Ábrela y da clic en **Accept invitation**.

> El repo es privado: sin aceptar la invitación, no podrás descargarlo.

---

## 3. Configurar Git (una sola vez)

Esto le dice a Git quién eres para que tus cambios lleven tu nombre. Usa el **mismo correo** de tu cuenta de GitHub:

```powershell
git config --global user.name "Tu Nombre"
git config --global user.email "tucorreo@ejemplo.com"
```

---

## 4. Descargar el proyecto

A esto se le llama **clonar**. Se hace **una sola vez**.

1. Abre una terminal en la carpeta donde quieras guardar tus proyectos (por ejemplo, Documentos).
2. Escribe:

```powershell
git clone https://github.com/sanickg/simulador-motor-dc-con-PID.git
```

3. La primera vez se abrirá una ventana del navegador pidiéndote iniciar sesión en GitHub. Hazlo y autoriza.
4. Entra a la carpeta que se creó:

```powershell
cd simulador-motor-dc-con-PID
```

5. (Opcional) Ábrela en VS Code:

```powershell
code .
```

---

## 5. Preparar el entorno de Python

Un **entorno virtual** (`venv`) es una "cajita" donde se instalan las librerías del proyecto sin ensuciar el resto de tu computadora. **Cada quien crea el suyo**; no se sube a GitHub.

Dentro de la carpeta del proyecto, haz esto **una sola vez**:

### 5.1 Crear el entorno

```powershell
python -m venv venv
```

### 5.2 Activarlo

```powershell
venv\Scripts\activate
```

Si funcionó, verás `(venv)` al inicio de la línea de la terminal.

> **Si sale un error en rojo** que habla de "ejecución de scripts deshabilitada", ejecuta esto una vez y vuelve a intentar:
>
> ```powershell
> Set-ExecutionPolicy -Scope CurrentUser RemoteSigned
> ```
>
> (Responde `S` si pregunta.)

### 5.3 Instalar las librerías del proyecto

Con el entorno activado (`(venv)` visible):

```powershell
pip install -r requirements.txt
```

> **Cada vez que abras una terminal nueva** para trabajar, tienes que activar el entorno otra vez (paso 5.2). Los pasos 5.1 y 5.3 solo se hacen una vez.

---

## 6. Correr el programa

Con el entorno activado (`(venv)` visible) y dentro de la carpeta del proyecto:

```powershell
python main.py
```

Debe abrirse una ventana con una gráfica de prueba. Si la ves, **tu entorno está bien configurado**.

---

## 7. Trabajo del día a día: traer y subir cambios

Este es el ciclo que van a repetir siempre. **Regla de oro: antes de empezar a trabajar, trae los cambios; al terminar, súbelos.**

### 7.1 Traer los cambios de los demás (ANTES de empezar a trabajar)

```powershell
git pull
```

### 7.2 Trabajar

Edita los archivos que necesites en VS Code y guarda (`Ctrl + S`).

### 7.3 Ver qué cambiaste (opcional pero útil)

```powershell
git status
```

Te muestra los archivos modificados.

### 7.4 Subir tus cambios

Son tres comandos, siempre en este orden:

```powershell
git add .
git commit -m "Descripción corta de lo que hiciste"
git push
```

- `git add .` → "prepara todos mis cambios".
- `git commit -m "..."` → "guarda un punto en la historia con este mensaje". Escribe algo claro, por ejemplo: `"Agrego modelo del motor"`.
- `git push` → "súbelo a GitHub".

### 7.5 Reglas para no pelearnos

- Haz `git pull` **siempre** antes de empezar.
- Haz commits **chicos y frecuentes**, no uno gigante al final de la semana.
- **Avisen en el grupo** en qué archivo están trabajando, para que dos personas no editen el mismo archivo al mismo tiempo.
- Nunca borren cosas de otros sin avisar.

### 7.6 Si Git dice que hay un "conflicto"

Pasa cuando dos personas cambiaron la misma parte del mismo archivo. **No entren en pánico ni borren nada.** Avisen al compañero que sabe más (el "traductor") y resuélvanlo juntos.

---

## 8. Instalar una librería nueva

Si alguien necesita una librería nueva (por ejemplo `pandas`):

1. Con el entorno activado:

```powershell
pip install pandas
```

2. Agrégala a `requirements.txt` (puedes abrir el archivo y escribir el nombre en una línea nueva), y súbelo con el ciclo normal (`add`, `commit`, `push`).
3. **Los demás**, después de hacer `git pull`, ejecutan:

```powershell
pip install -r requirements.txt
```

---

## 9. Problemas comunes

| Problema | Solución |
|---|---|
| `python` no se reconoce como comando | Reinstala Python y marca **"Add python.exe to PATH"**. Cierra y abre la terminal. |
| `git` no se reconoce como comando | Cierra y vuelve a abrir la terminal. Si sigue, reinstala Git. |
| `pip` no se reconoce | Usa `python -m pip install -r requirements.txt`. |
| No aparece `(venv)` en la terminal | Falta activar el entorno: `venv\Scripts\activate` (paso 5.2). |
| `ModuleNotFoundError: No module named 'numpy'` (o similar) | Falta instalar librerías o no tienes el entorno activo: activa `venv` y corre `pip install -r requirements.txt`. |
| `git clone` dice "repository not found" | No aceptaste la invitación, o iniciaste sesión con otra cuenta de GitHub. |
| `git push` dice "rejected" / "fetch first" | Alguien subió cambios antes que tú. Haz `git pull` y luego `git push` otra vez. |
| La ventana de la gráfica no aparece | Revisa que no haya errores en rojo en la terminal y que el entorno esté activo. |

---

## 10. Chuleta rápida de comandos

| Quiero... | Comando |
|---|---|
| Descargar el proyecto (1ª vez) | `git clone https://github.com/sanickg/simulador-motor-dc-con-PID.git` |
| Activar el entorno | `venv\Scripts\activate` |
| Instalar librerías | `pip install -r requirements.txt` |
| Correr el programa | `python main.py` |
| Traer cambios de los demás | `git pull` |
| Ver qué cambié | `git status` |
| Subir mis cambios | `git add .` → `git commit -m "mensaje"` → `git push` |
| Salir del entorno | `deactivate` |

---

## Estructura del proyecto

```
simulador-motor-dc-con-PID/
├── README.md          <- esta guía
├── requirements.txt   <- lista de librerías de Python
├── .gitignore         <- archivos que Git debe ignorar (como venv)
├── main.py            <- programa principal
└── venv/              <- tu entorno virtual (NO se sube a GitHub)
```