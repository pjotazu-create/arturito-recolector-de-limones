#!/usr/bin/env bash
# Vigila los agentes micro-ROS de la base (S3) y del brazo (WROOM) cada 5 s; lo lanza arrancar_pi.sh.
# - Agente muerto con la placa en el USB (1/12: se cayó el de la base; o el cable volvió a conectarse) -> lo relanza.
# - Agente vivo sin sesión > 10 s (3/12 13:48: S3 muda) -> solo lo anota: hace falta reiniciar la placa y eso va con
#   los 12 V apagados (regla del repo), no lo hace solo. Los cortes normales se rehacen en ~0,1-1,6 s.
# Log: ~/logs/vigilar_agentes.log
source /opt/ros/jazzy/setup.bash
source ~/microros_ws/install/local_setup.bash
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
LOG=~/logs/vigilar_agentes.log
declare -A AVISADO

ultimo_evento() {   # "established" o "closed" y su hora (s) según el registro del agente
  grep -a -o -E "^\S*\[[0-9.]+\].*(establish|destroy)_session" "$1" 2>/dev/null | tail -1 |
    sed -E 's/.*\[([0-9]+)\..*(establish|destroy)_session/\2 \1/'
}

vigilar() {   # nombre, patrón del puerto, log del agente
  local nombre=$1 patron=$2 log=$3 puerto
  puerto=$(ls $patron 2>/dev/null | head -1)
  if ! pgrep -f "[m]icro_ros_agent serial --dev $patron" > /dev/null; then   # el glob vale como regex
    if [ -n "$puerto" ]; then
      echo "$(date +%T) $nombre: agente caído, lo relanzo en $puerto" >> "$LOG"
      nohup setsid ros2 run micro_ros_agent micro_ros_agent serial --dev "$puerto" > "$log" 2>&1 < /dev/null &
      sleep 3
    fi
    return
  fi
  read -r evento hora <<< "$(ultimo_evento "$log")"
  if [ "$evento" = destroy ] && [ $(( $(date +%s) - ${hora:-0} )) -gt 10 ]; then
    [ -z "${AVISADO[$nombre]}" ] && echo "$(date +%T) $nombre: sin sesión hace > 10 s (agente vivo): reiniciar la placa con los 12 V apagados" >> "$LOG"
    AVISADO[$nombre]=1
  else
    AVISADO[$nombre]=
  fi
}

echo "$(date "+%F %T") vigilancia de agentes arrancada" >> "$LOG"
while true; do
  vigilar base '/dev/serial/by-id/usb-Espressif_USB_JTAG*' ~/logs/agente_base.log
  vigilar brazo /dev/serial/by-id/usb-1a86_USB_Serial-if00-port0 ~/logs/agente_brazo.log
  sleep 5
done
