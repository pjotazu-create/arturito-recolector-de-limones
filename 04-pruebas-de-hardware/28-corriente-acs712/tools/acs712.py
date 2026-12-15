#!/usr/bin/env python3
"""28-corriente-acs712: grabar el CSV de la WROOM y graficar I vs t.

  grabar   abre el puerto, guarda las líneas CSV en resultados/acs712_<ensayo>_AAAAMMDD_HHMMSS.csv y manda al firmware
           lo que se escribe en la terminal (a 90, a 0, c, s, ...). Los comandos enviados y los mensajes "#" del
           firmware quedan en el CSV como comentarios con su t_ms, para marcarlos en el gráfico. Ctrl+C termina.
           Con --secuencia corre sola: "a 90; 2; a 0; 3; s" (un número = esperar esos segundos).
  graficar dibuja I y grados vs t de uno o más CSV (PNG al lado del CSV, o --mostrar).

Abrir el puerto reinicia la WROOM: abrirlo con los 12 V APAGADOS y prenderlos después (el firmware arranca con
el servo suelto y los IBT-2 en bajo). Después de prender los 12 V, "c" recalibra el cero.

En la Pi (pyserial del venv de esptool; matplotlib puede no estar: graficar en la notebook):
  ~/venvs/esptool/bin/python acs712.py grabar --ensayo quieto --segundos 20
"""
import argparse
import csv
import datetime as dt
import pathlib
import sys
import threading
import time

PUERTO = "/dev/serial/by-id/usb-1a86_USB_Serial-if00-port0"
RESULTADOS = pathlib.Path(__file__).resolve().parent.parent / "resultados"
ENCABEZADO = "t_ms,grados,mV_crudo,I_A"


def grabar(args):
    import serial

    RESULTADOS.mkdir(exist_ok=True)
    sello = dt.datetime.now().strftime("%Y%m%d_%H%M%S")
    ruta = RESULTADOS / f"acs712_{args.ensayo}_{sello}.csv"
    ser = serial.Serial(args.puerto, 115200, timeout=0.2)
    ultimo_t = [0]
    lock = threading.Lock()
    fin = threading.Event()

    with open(ruta, "w", encoding="utf-8") as f:
        f.write(f"# ensayo={args.ensayo} inicio={sello}\n")
        f.write(ENCABEZADO + "\n")

        def anotar(texto):
            with lock:
                f.write(f"# t_ms={ultimo_t[0]} {texto}\n")
                f.flush()

        def enviar(cmd):
            ser.write((cmd + "\n").encode())
            anotar(f">> {cmd}")
            print(f">> {cmd}")

        def entrada():
            for linea in sys.stdin:
                linea = linea.strip()
                if linea:
                    enviar(linea)
            # Fin de la entrada (p. ej. < /dev/null): se sigue grabando hasta --segundos o Ctrl+C.

        def secuencia(pasos):
            time.sleep(1.0)
            for paso in pasos:
                if fin.is_set():
                    return
                try:
                    time.sleep(float(paso))
                except ValueError:
                    enviar(paso)
            fin.set()

        if args.secuencia:
            pasos = [p.strip() for p in args.secuencia.split(";") if p.strip()]
            threading.Thread(target=secuencia, args=(pasos,), daemon=True).start()
        else:
            threading.Thread(target=entrada, daemon=True).start()

        print(f"Grabando en {ruta} (Ctrl+C para terminar)")
        t_fin = time.monotonic() + args.segundos if args.segundos else None
        n = 0
        try:
            while not fin.is_set() and (t_fin is None or time.monotonic() < t_fin):
                crudo = ser.readline()
                if not crudo:
                    continue
                linea = crudo.decode(errors="replace").strip()
                if not linea or linea == ENCABEZADO:
                    continue
                if linea.startswith("#"):
                    print(linea)
                    anotar(linea.lstrip("# "))
                    continue
                partes = linea.split(",")
                if len(partes) != 4:
                    continue
                try:
                    ultimo_t[0] = int(partes[0])
                    i = float(partes[3])
                except ValueError:
                    continue
                with lock:
                    f.write(linea + "\n")
                n += 1
                if n % 25 == 0:  # 2 por segundo en la terminal
                    print(f"t={ultimo_t[0]/1000:7.2f} s  grados={partes[1]:>5}  mV={partes[2]:>7}  I={i:+.3f} A")
        except KeyboardInterrupt:
            pass
        finally:
            ser.close()
    print(f"{n} líneas en {ruta}")


def leer(ruta):
    t, g, mv, i, eventos = [], [], [], [], []
    with open(ruta, encoding="utf-8") as f:
        for linea in f:
            linea = linea.strip()
            if linea.startswith("# t_ms="):
                tms, _, texto = linea[len("# t_ms="):].partition(" ")
                eventos.append((int(tms) / 1000, texto))
                continue
            if not linea or linea.startswith("#") or linea == ENCABEZADO:
                continue
            fila = next(csv.reader([linea]))
            t.append(int(fila[0]) / 1000)
            g.append(float(fila[1]))
            mv.append(float(fila[2]))
            i.append(float(fila[3]))
    return t, g, mv, i, eventos


def graficar(args):
    import matplotlib

    if not args.mostrar:
        matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    import statistics

    for ruta in map(pathlib.Path, args.csv):
        t, g, mv, i, eventos = leer(ruta)
        if not t:
            print(f"{ruta}: sin datos")
            continue
        t0 = t[0]
        t = [x - t0 for x in t]
        fig, (ax1, ax2) = plt.subplots(2, 1, sharex=True, figsize=(10, 6), height_ratios=[3, 1])
        ax1.plot(t, i, lw=1, color="tab:red")
        ax1.set_ylabel("I [A]")
        ax1.grid(alpha=0.3)
        ax1.axhline(0, color="k", lw=0.5)
        ax2.plot(t, g, lw=1, color="tab:blue")
        ax2.set_ylabel("apertura [°]")
        ax2.set_xlabel("t [s]")
        ax2.grid(alpha=0.3)
        for te, texto in eventos:
            if texto.startswith(">>") or texto.startswith("CORTE"):
                for ax in (ax1, ax2):
                    ax.axvline(te - t0, color="gray", lw=0.6, ls="--")
                ax1.annotate(texto.replace(">> ", ""), (te - t0, 1), xycoords=("data", "axes fraction"),
                             rotation=90, va="top", ha="right", fontsize=8, color="gray")
        sd = statistics.pstdev(i)
        ax1.set_title(f"{ruta.name}\nI: media {statistics.mean(i):+.3f} A, desvío {sd*1000:.1f} mA, "
                      f"máx {max(i):+.3f} A, mín {min(i):+.3f} A", fontsize=9)
        fig.tight_layout()
        if args.mostrar:
            plt.show()
        else:
            png = ruta.with_suffix(".png")
            fig.savefig(png, dpi=120)
            print(png)
        plt.close(fig)


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = p.add_subparsers(dest="cmd", required=True)
    g = sub.add_parser("grabar")
    g.add_argument("--ensayo", default="prueba", help="va en el nombre del CSV (quieto, vacio, limon, ...)")
    g.add_argument("--puerto", default=PUERTO)
    g.add_argument("--segundos", type=float, default=0, help="terminar solo después de N s (0 = Ctrl+C)")
    g.add_argument("--secuencia", help='comandos y esperas separados por ";", p. ej. "a 90; 2; a 0; 3; s"')
    g.set_defaults(func=grabar)
    q = sub.add_parser("graficar")
    q.add_argument("csv", nargs="+")
    q.add_argument("--mostrar", action="store_true", help="ventana en lugar de PNG")
    q.set_defaults(func=graficar)
    args = p.parse_args()
    args.func(args)


if __name__ == "__main__":
    main()
