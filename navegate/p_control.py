"""
Simulación en espacio de estados de un motor DC con encoder y PID discreto.
Modelo simplificado (discreto, dt = 20 ms como en tu código ESP32):

Estados: x = [posición (rad), velocidad (rad/s)]
Entrada:   u = PWM (limitado a [-220, 220])

x[k+1] = A * x[k] + B * u[k]
y[k]   = C * x[k]        (salida = velocidad)

Ecuaciones físicas simplificadas:
  velocidad[k+1] = velocidad[k] + dt * (alpha * PWM[k] - beta * velocidad[k])
  posición[k+1]  = posición[k]  + dt * velocidad[k]

PID discreto:
  e[k]     = setpoint - velocidad[k]
  integral += e[k] * dt
  derivado = (e[k] - e_prev) / dt
  PWM      = kp*e + ki*integral + kd*derivado
"""

import numpy as np

try:
    import matplotlib.pyplot as plt
    HAS_MPL = True
except ImportError:
    HAS_MPL = False
    print("matplotlib no instalado. Se imprimirán resúmenes por consola.")


def simulate_motor(kp, ki, kd, setpoint=10.0, t_final=5.0, dt=0.02,
                   alpha=0.05, beta=0.5, pwm_limit=220.0, deadband=1.0):
    """
    Simula un motor con PID en lazo cerrado.
    Devuelve tiempos, velocidad real y PWM aplicado.
    """
    n_steps = int(t_final / dt)
    t = np.linspace(0, t_final, n_steps)

    # Estados: [posición, velocidad]
    x = np.zeros((2, n_steps))
    pwm_hist = np.zeros(n_steps)
    error_hist = np.zeros(n_steps)

    integral = 0.0
    e_prev = 0.0

    for k in range(n_steps - 1):
        velocidad = x[1, k]
        e = setpoint - velocidad

        # Deadband: si el error es muy chico, no aplicar esfuerzo
        if abs(e) < deadband:
            pwm = 0.0
            integral = 0.0  # anti-windup simple
        else:
            integral += e * dt
            derivado = (e - e_prev) / dt

            pwm = kp * e + ki * integral + kd * derivado
            pwm = np.clip(pwm, -pwm_limit, pwm_limit)

        e_prev = e
        pwm_hist[k] = pwm
        error_hist[k] = e

        # Espacio de estados discreto
        x[1, k + 1] = velocidad + dt * (alpha * pwm - beta * velocidad)
        x[0, k + 1] = x[0, k] + dt * velocidad

    return t, x[1, :], pwm_hist


def main():
    # Tres casos para comparar
    casos = [
        ("Tus ganancias (1.8, 0.8, 0.15)", 1.8, 0.8, 0.15),
        ("Recomendado inicio (0.4, 0.05, 0.02)", 0.4, 0.05, 0.02),
        ("Conservador (0.2, 0.02, 0.01)", 0.2, 0.02, 0.01),
    ]

    resultados = []

    for nombre, kp, ki, kd in casos:
        t, vel, pwm = simulate_motor(
            kp=kp, ki=ki, kd=kd,
            setpoint=10.0,   # rad/s de referencia
            t_final=5.0,
            dt=0.02,
            alpha=0.05,      # ganancia motor (rad/s^2 por unidad PWM)
            beta=0.5,        # fricción viscosa
            pwm_limit=220.0,
            deadband=1.0     # RPM
        )
        resultados.append((nombre, t, vel, pwm))

        # Métricas simples
        tiempo_estable = t[-1]
        sobreimpulso = (np.max(vel) - 10.0) / 10.0 * 100 if np.max(vel) > 10 else 0
        oscila = np.std(vel[-int(2.0/dt):])  # desviación estándar en últimos 2 s
        print(f"\n=== {nombre} ===")
        print(f"  kp={kp}, ki={ki}, kd={kd}")
        print(f"  Velocidad final promedio (últimos 1 s): {np.mean(vel[-int(1.0/dt):]):.3f} rad/s")
        print(f"  Sobreimpulso máximo: {sobreimpulso:.1f} %")
        print(f"  Desviación estándar últimos 2 s: {oscila:.4f} rad/s")
        print(f"  PWM máximo aplicado: {np.max(np.abs(pwm)):.1f}")

    if HAS_MPL:
        fig, axs = plt.subplots(2, 1, figsize=(10, 7), sharex=True)

        for nombre, t, vel, pwm in resultados:
            axs[0].plot(t, vel, label=nombre)
            axs[1].plot(t, pwm, label=nombre)

        axs[0].axhline(10.0, color='k', linestyle='--', label='Setpoint 10 rad/s')
        axs[0].set_ylabel('Velocidad (rad/s)')
        axs[0].set_title('Respuesta del motor en lazo cerrado con PID')
        axs[0].legend()
        axs[0].grid(True)

        axs[1].set_ylabel('PWM')
        axs[1].set_xlabel('Tiempo (s)')
        axs[1].legend()
        axs[1].grid(True)

        plt.tight_layout()
        plt.savefig("respuesta_pid_motor.png")
        print("\nGráfica guardada como 'respuesta_pid_motor.png'")
    else:
        print("\nInstala matplotlib para ver gráficos: pip install matplotlib")


if __name__ == "__main__":