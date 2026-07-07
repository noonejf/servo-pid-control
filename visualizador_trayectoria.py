"""
VISUALIZADOR DE TRAYECTORIA DEL ROBOT
======================================

Este script te ayuda a:
1. Visualizar la trayectoria deseada generada por MATLAB
2. Leer datos del Serial Monitor del robot
3. Graficar la trayectoria real vs la deseada
4. Analizar el error de seguimiento

CÓMO USAR:
----------
1. Opción 1 - Solo visualizar trayectoria deseada:
   python visualizador_trayectoria.py

2. Opción 2 - Analizar datos del robot:
   - Copia los datos del Serial Monitor a un archivo "datos_robot.csv"
   - python visualizador_trayectoria.py datos_robot.csv
"""

import numpy as np
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation
import sys

class TrayectoriaRobot:
    """Genera la misma trayectoria que el código MATLAB"""
    
    def __init__(self):
        # Segmento 1
        self.v1 = 0.2
        self.dist1 = 1.0
        self.t1 = self.dist1 / self.v1
        
        # Segmento 2
        self.v2 = 0.2
        self.R2 = 0.3
        self.xc2 = 1.0
        self.yc2 = 0.3
        self.longitud_arco2 = self.R2 * (3 * np.pi / 2)
        self.t2 = self.longitud_arco2 / self.v2
        self.w2 = self.v2 / self.R2
        
        # Segmento 3
        self.v3 = 0.1
        self.R3 = 0.1
        self.xc3 = 0.6
        self.yc3 = 0.3
        self.longitud_arco3 = self.R3 * (np.pi / 2)
        self.t3 = self.longitud_arco3 / self.v3
        self.w3 = self.v3 / self.R3
        
        # Segmento 4
        self.v4 = 0.2
        self.t4 = 0.2 / self.v4
        self.xd04 = 0.6
        self.yd04 = 0.2
        
        # Segmento 5
        self.v5 = 0.1
        self.R5 = 0.1
        self.xc5 = 0.4
        self.yc5 = 0.3
        self.longitud_arco5 = self.R5 * (np.pi / 2)
        self.t5 = self.longitud_arco5 / self.v5
        self.w5 = self.v5 / self.R5
        
        # Segmento 6
        self.v6 = 0.2
        self.R6 = 0.3
        self.xc6 = 0.0
        self.yc6 = 0.3
        self.longitud_arco6 = self.R6 * (3 * np.pi / 2)
        self.t6 = self.longitud_arco6 / self.v6
        self.w6 = self.v6 / self.R6
        
        # Tiempos acumulados
        self.T1 = self.t1
        self.T2 = self.t1 + self.t2
        self.T3 = self.t1 + self.t2 + self.t3
        self.T4 = self.t1 + self.t2 + self.t3 + self.t4
        self.T5 = self.t1 + self.t2 + self.t3 + self.t4 + self.t5
        self.T6 = self.t1 + self.t2 + self.t3 + self.t4 + self.t5 + self.t6
    
    def generar(self, t):
        """Genera posición y velocidad deseada en el tiempo t"""
        xd, yd, xdp, ydp = 0.0, 0.0, 0.0, 0.0
        
        if 0 <= t < self.T1:
            # Segmento 1: Línea recta
            xd = self.v1 * t
            yd = 0
            xdp = self.v1
            ydp = 0
            
        elif self.T1 <= t < self.T2:
            # Segmento 2: Arco grande
            dt = t - self.T1
            theta = -np.pi/2 + self.w2 * dt
            
            xd = self.xc2 + self.R2 * np.cos(theta)
            yd = self.yc2 + self.R2 * np.sin(theta)
            xdp = -self.v2 * np.sin(theta)
            ydp = self.v2 * np.cos(theta)
            
        elif self.T2 <= t < self.T3:
            # Segmento 3: Arco pequeño
            dt = t - self.T2
            theta = 0 - self.w3 * dt
            
            xd = self.xc3 + self.R3 * np.cos(theta)
            yd = self.yc3 + self.R3 * np.sin(theta)
            xdp = self.v3 * np.sin(theta)
            ydp = -self.v3 * np.cos(theta)
            
        elif self.T3 <= t < self.T4:
            # Segmento 4: Línea recta corta
            dt = t - self.T3
            xd = self.xd04 - self.v4 * dt
            yd = self.yd04
            xdp = -self.v4
            ydp = 0
            
        elif self.T4 <= t < self.T5:
            # Segmento 5: Arco pequeño
            dt = t - self.T4
            theta = -np.pi/2 - self.w5 * dt
            
            xd = self.xc5 + self.R5 * np.cos(theta)
            yd = self.yc5 + self.R5 * np.sin(theta)
            xdp = self.v5 * np.sin(theta)
            ydp = -self.v5 * np.cos(theta)
            
        elif self.T5 <= t < self.T6:
            # Segmento 6: Arco grande final
            dt = t - self.T5
            theta = 0 + self.w6 * dt
            
            xd = self.xc6 + self.R6 * np.cos(theta)
            yd = self.yc6 + self.R6 * np.sin(theta)
            xdp = -self.v6 * np.sin(theta)
            ydp = self.v6 * np.cos(theta)
        
        return xd, yd, xdp, ydp


def visualizar_trayectoria_deseada():
    """Visualiza solo la trayectoria deseada"""
    print("Generando visualización de trayectoria deseada...")
    
    traj = TrayectoriaRobot()
    
    # Generar puntos de la trayectoria
    tiempo = np.linspace(0, traj.T6, 500)
    xd_array = []
    yd_array = []
    
    for t in tiempo:
        xd, yd, _, _ = traj.generar(t)
        xd_array.append(xd)
        yd_array.append(yd)
    
    # Crear figura
    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(14, 6))
    
    # Gráfico 1: Trayectoria en el plano XY
    ax1.plot(xd_array, yd_array, 'b-', linewidth=2, label='Trayectoria deseada')
    ax1.plot(0, 0, 'go', markersize=15, label='Inicio')
    ax1.plot(xd_array[-1], yd_array[-1], 'ro', markersize=15, label='Fin')
    ax1.set_xlabel('X [m]', fontsize=12)
    ax1.set_ylabel('Y [m]', fontsize=12)
    ax1.set_title('Trayectoria en el Plano XY', fontsize=14, weight='bold')
    ax1.grid(True, alpha=0.3)
    ax1.axis('equal')
    ax1.legend(fontsize=10)
    
    # Marcar segmentos
    tiempos_segmentos = [0, traj.T1, traj.T2, traj.T3, traj.T4, traj.T5, traj.T6]
    for i, t_seg in enumerate(tiempos_segmentos):
        idx = int((t_seg / traj.T6) * (len(tiempo) - 1))
        if idx < len(xd_array):
            ax1.plot(xd_array[idx], yd_array[idx], 'ko', markersize=8)
            ax1.text(xd_array[idx] + 0.05, yd_array[idx] + 0.05, 
                    f'S{i}', fontsize=9, weight='bold')
    
    # Gráfico 2: Posición vs Tiempo
    ax2.plot(tiempo, xd_array, 'b-', linewidth=2, label='X(t)')
    ax2.plot(tiempo, yd_array, 'r-', linewidth=2, label='Y(t)')
    ax2.set_xlabel('Tiempo [s]', fontsize=12)
    ax2.set_ylabel('Posición [m]', fontsize=12)
    ax2.set_title('Posición vs Tiempo', fontsize=14, weight='bold')
    ax2.grid(True, alpha=0.3)
    ax2.legend(fontsize=10)
    
    # Marcar transiciones entre segmentos
    for t_seg in tiempos_segmentos[1:-1]:
        ax2.axvline(x=t_seg, color='gray', linestyle='--', alpha=0.5)
    
    plt.tight_layout()
    plt.savefig('trayectoria_deseada.png', dpi=150, bbox_inches='tight')
    print("✓ Gráfico guardado como 'trayectoria_deseada.png'")
    plt.show()


def analizar_datos_robot(archivo_datos):
    """Analiza datos reales del robot comparados con la trayectoria deseada"""
    print(f"Cargando datos desde {archivo_datos}...")
    
    try:
        # Leer datos del CSV
        # Formato esperado: t,x,y,theta,xd,yd,vA,vB
        datos = np.loadtxt(archivo_datos, delimiter=',', skiprows=1)
        
        t_real = datos[:, 0]
        x_real = datos[:, 1]
        y_real = datos[:, 2]
        theta_real = datos[:, 3]
        xd_real = datos[:, 4]
        yd_real = datos[:, 5]
        vA_real = datos[:, 6]
        vB_real = datos[:, 7]
        
    except Exception as e:
        print(f"Error al cargar datos: {e}")
        print("\nFormato esperado del archivo CSV:")
        print("t,x,y,theta,xd,yd,vA,vB")
        print("0.000,0.0000,0.0000,0.00,0.0000,0.0000,0.0,0.0")
        print("0.200,0.0123,0.0005,0.50,0.0400,0.0000,125.3,127.8")
        print("...")
        return
    
    # Calcular errores
    error_x = xd_real - x_real
    error_y = yd_real - y_real
    error_posicion = np.sqrt(error_x**2 + error_y**2)
    
    # Crear figura con 4 subplots
    fig = plt.figure(figsize=(16, 10))
    
    # Subplot 1: Trayectoria 2D
    ax1 = plt.subplot(2, 2, 1)
    ax1.plot(xd_real, yd_real, 'g--', linewidth=2, label='Trayectoria deseada', alpha=0.7)
    ax1.plot(x_real, y_real, 'b-', linewidth=2, label='Trayectoria real')
    ax1.plot(x_real[0], y_real[0], 'go', markersize=12, label='Inicio')
    ax1.plot(x_real[-1], y_real[-1], 'ro', markersize=12, label='Fin')
    
    # Marcar algunos puntos para ver dirección
    step = max(1, len(x_real) // 20)
    for i in range(0, len(x_real), step):
        dx = 0.05 * np.cos(np.radians(theta_real[i]))
        dy = 0.05 * np.sin(np.radians(theta_real[i]))
        ax1.arrow(x_real[i], y_real[i], dx, dy,
                 head_width=0.02, head_length=0.02,
                 fc='blue', ec='blue', alpha=0.5)
    
    ax1.set_xlabel('X [m]', fontsize=11)
    ax1.set_ylabel('Y [m]', fontsize=11)
    ax1.set_title('Trayectoria Real vs Deseada', fontsize=13, weight='bold')
    ax1.grid(True, alpha=0.3)
    ax1.axis('equal')
    ax1.legend(fontsize=9)
    
    # Subplot 2: Error de posición vs tiempo
    ax2 = plt.subplot(2, 2, 2)
    ax2.plot(t_real, error_posicion * 100, 'r-', linewidth=2)
    ax2.fill_between(t_real, 0, error_posicion * 100, alpha=0.3, color='red')
    ax2.set_xlabel('Tiempo [s]', fontsize=11)
    ax2.set_ylabel('Error de posición [cm]', fontsize=11)
    ax2.set_title('Error de Seguimiento', fontsize=13, weight='bold')
    ax2.grid(True, alpha=0.3)
    
    # Mostrar estadísticas
    error_medio = np.mean(error_posicion) * 100
    error_max = np.max(error_posicion) * 100
    error_rms = np.sqrt(np.mean(error_posicion**2)) * 100
    
    stats_text = f'Error medio: {error_medio:.2f} cm\n'
    stats_text += f'Error máximo: {error_max:.2f} cm\n'
    stats_text += f'Error RMS: {error_rms:.2f} cm'
    
    ax2.text(0.98, 0.97, stats_text,
            transform=ax2.transAxes,
            fontsize=10,
            verticalalignment='top',
            horizontalalignment='right',
            bbox=dict(boxstyle='round', facecolor='yellow', alpha=0.8))
    
    # Subplot 3: Posición X e Y vs tiempo
    ax3 = plt.subplot(2, 2, 3)
    ax3.plot(t_real, xd_real, 'g--', linewidth=2, label='Xd (deseada)', alpha=0.7)
    ax3.plot(t_real, x_real, 'b-', linewidth=2, label='X (real)')
    ax3.plot(t_real, yd_real, 'orange', linestyle='--', linewidth=2, label='Yd (deseada)', alpha=0.7)
    ax3.plot(t_real, y_real, 'r-', linewidth=2, label='Y (real)')
    ax3.set_xlabel('Tiempo [s]', fontsize=11)
    ax3.set_ylabel('Posición [m]', fontsize=11)
    ax3.set_title('Posición X e Y vs Tiempo', fontsize=13, weight='bold')
    ax3.grid(True, alpha=0.3)
    ax3.legend(fontsize=9)
    
    # Subplot 4: Velocidades de motores
    ax4 = plt.subplot(2, 2, 4)
    ax4.plot(t_real, vA_real, 'b-', linewidth=2, label='Motor A (derecha)')
    ax4.plot(t_real, vB_real, 'r-', linewidth=2, label='Motor B (izquierda)')
    ax4.set_xlabel('Tiempo [s]', fontsize=11)
    ax4.set_ylabel('Velocidad angular [°/s]', fontsize=11)
    ax4.set_title('Velocidades de Motores', fontsize=13, weight='bold')
    ax4.grid(True, alpha=0.3)
    ax4.legend(fontsize=9)
    ax4.axhline(y=0, color='k', linestyle='-', linewidth=0.5)
    
    plt.tight_layout()
    plt.savefig('analisis_trayectoria_robot.png', dpi=150, bbox_inches='tight')
    print("✓ Análisis guardado como 'analisis_trayectoria_robot.png'")
    
    # Imprimir resumen
    print("\n" + "="*60)
    print("RESUMEN DEL DESEMPEÑO")
    print("="*60)
    print(f"Tiempo total de ejecución: {t_real[-1]:.2f} segundos")
    print(f"Distancia recorrida: {np.sum(np.sqrt(np.diff(x_real)**2 + np.diff(y_real)**2)):.3f} m")
    print(f"\nError de seguimiento:")
    print(f"  • Error medio: {error_medio:.2f} cm")
    print(f"  • Error máximo: {error_max:.2f} cm")
    print(f"  • Error RMS: {error_rms:.2f} cm")
    print(f"\nVelocidades de motores:")
    print(f"  • Motor A - Promedio: {np.mean(np.abs(vA_real)):.1f} °/s, Máximo: {np.max(np.abs(vA_real)):.1f} °/s")
    print(f"  • Motor B - Promedio: {np.mean(np.abs(vB_real)):.1f} °/s, Máximo: {np.max(np.abs(vB_real)):.1f} °/s")
    print("="*60)
    
    plt.show()


def main():
    print("\n" + "="*70)
    print(" VISUALIZADOR DE TRAYECTORIA DEL ROBOT MÓVIL")
    print("="*70 + "\n")
    
    if len(sys.argv) > 1:
        # Si se proporciona un archivo, analizar datos reales
        archivo = sys.argv[1]
        analizar_datos_robot(archivo)
    else:
        # Solo visualizar trayectoria deseada
        print("Modo: Visualización de trayectoria deseada")
        print("(Para analizar datos reales, usa: python script.py datos_robot.csv)\n")
        visualizar_trayectoria_deseada()


if __name__ == "__main__":
    main()