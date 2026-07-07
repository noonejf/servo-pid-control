"""
VISUALIZADOR SIMPLE - SOLO DATA REAL
=====================================

Lee el CSV del robot y muestra lo que hizo, sin comparar con nada.

USO:
python visualizar_real.py datos_robot.csv
"""

import numpy as np
import matplotlib.pyplot as plt
import sys

def visualizar_trayectoria_real(archivo):
    print(f"\nCargando datos desde {archivo}...")
    
    try:
        datos = []
        with open(archivo, 'r') as f:
            for line in f:
                try:
                    values = [float(x) for x in line.strip().split(',')]
                    if len(values) == 8:
                        datos.append(values)
                except:
                    continue
        
        if len(datos) == 0:
            print("❌ No se encontraron datos válidos")
            return
        
        datos = np.array(datos)
        
        t = datos[:, 0]
        x = datos[:, 1]
        y = datos[:, 2]
        theta = datos[:, 3]
        xd = datos[:, 4]
        yd = datos[:, 5]
        vA = datos[:, 6]
        vB = datos[:, 7]
        
    except Exception as e:
        print(f"❌ Error: {e}")
        return
    
    # Crear figura
    fig = plt.figure(figsize=(16, 10))
    
    # ========================================================================
    # GRÁFICO 1: Trayectoria en XY
    # ========================================================================
    ax1 = plt.subplot(2, 2, 1)
    ax1.plot(x, y, 'b-', linewidth=2, label='Trayectoria real')
    ax1.plot(x[0], y[0], 'go', markersize=15, label='Inicio')
    ax1.plot(x[-1], y[-1], 'ro', markersize=15, label='Fin')
    
    # Flechas de dirección
    step = max(1, len(x) // 15)
    for i in range(0, len(x), step):
        dx = 0.05 * np.cos(np.radians(theta[i]))
        dy = 0.05 * np.sin(np.radians(theta[i]))
        ax1.arrow(x[i], y[i], dx, dy,
                 head_width=0.02, head_length=0.02,
                 fc='blue', ec='blue', alpha=0.5)
    
    ax1.set_xlabel('X [m]', fontsize=12)
    ax1.set_ylabel('Y [m]', fontsize=12)
    ax1.set_title('Trayectoria Real del Robot', fontsize=14, weight='bold')
    ax1.grid(True, alpha=0.3)
    ax1.axis('equal')
    ax1.legend(fontsize=10)
    
    # ========================================================================
    # GRÁFICO 2: Posición X, Y vs Tiempo
    # ========================================================================
    ax2 = plt.subplot(2, 2, 2)
    ax2.plot(t, x, 'b-', linewidth=2, label='X')
    ax2.plot(t, y, 'r-', linewidth=2, label='Y')
    ax2.set_xlabel('Tiempo [s]', fontsize=12)
    ax2.set_ylabel('Posición [m]', fontsize=12)
    ax2.set_title('Posición vs Tiempo', fontsize=14, weight='bold')
    ax2.grid(True, alpha=0.3)
    ax2.legend(fontsize=10)
    
    # ========================================================================
    # GRÁFICO 3: Orientación vs Tiempo
    # ========================================================================
    ax3 = plt.subplot(2, 2, 3)
    ax3.plot(t, theta, 'g-', linewidth=2)
    ax3.set_xlabel('Tiempo [s]', fontsize=12)
    ax3.set_ylabel('Orientación [°]', fontsize=12)
    ax3.set_title('Orientación del Robot', fontsize=14, weight='bold')
    ax3.grid(True, alpha=0.3)
    ax3.axhline(y=0, color='k', linestyle='--', alpha=0.3)
    
    # ========================================================================
    # GRÁFICO 4: Velocidades de Motores
    # ========================================================================
    ax4 = plt.subplot(2, 2, 4)
    ax4.plot(t, vA, 'b-', linewidth=2, label='Motor A (derecha)')
    ax4.plot(t, vB, 'r-', linewidth=2, label='Motor B (izquierda)')
    ax4.set_xlabel('Tiempo [s]', fontsize=12)
    ax4.set_ylabel('Velocidad [°/s]', fontsize=12)
    ax4.set_title('Velocidades de Motores', fontsize=14, weight='bold')
    ax4.grid(True, alpha=0.3)
    ax4.legend(fontsize=10)
    ax4.axhline(y=0, color='k', linestyle='-', linewidth=0.5)
    
    plt.tight_layout()
    plt.savefig('trayectoria_real.png', dpi=150, bbox_inches='tight')
    print("✅ Gráfico guardado: trayectoria_real.png")
    
    # ========================================================================
    # ESTADÍSTICAS
    # ========================================================================
    print("\n" + "="*60)
    print("ESTADÍSTICAS DE LA TRAYECTORIA")
    print("="*60)
    print(f"Tiempo total: {t[-1]:.2f} segundos")
    
    distancia = 0
    for i in range(1, len(x)):
        dx = x[i] - x[i-1]
        dy = y[i] - y[i-1]
        distancia += np.sqrt(dx**2 + dy**2)
    
    print(f"Distancia recorrida: {distancia:.3f} m")
    print(f"Posición final: X={x[-1]:.3f} m, Y={y[-1]:.3f} m")
    print(f"Orientación final: {theta[-1]:.1f}°")
    print(f"\nVelocidades de motores:")
    print(f"  Motor A - Promedio: {np.mean(np.abs(vA)):.1f} °/s, Máximo: {np.max(np.abs(vA)):.1f} °/s")
    print(f"  Motor B - Promedio: {np.mean(np.abs(vB)):.1f} °/s, Máximo: {np.max(np.abs(vB)):.1f} °/s")
    print("="*60 + "\n")
    
    plt.show()

def main():
    print("\n" + "="*60)
    print("VISUALIZADOR DE TRAYECTORIA REAL")
    print("="*60)
    
    if len(sys.argv) < 2:
        print("\n❌ Error: Falta el archivo de datos")
        print("\nUso:")
        print("  python visualizar_real.py datos_robot.csv")
        print("\nFormato del CSV:")
        print("  t,x,y,theta,xd,yd,vA,vB")
        return
    
    archivo = sys.argv[1]
    visualizar_trayectoria_real(archivo)

if __name__ == "__main__":
    main()