package org.firstinspires.ftc.teamcode.Subsystems;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.hardware.HardwareMap;

/**
 * Subsistema para goBILDA Prism RGB LED Driver (SKU: 3118-2855-0001).
 * Estados visuales:
 * - Init: Rainbow
 * - Normal Alianza Roja: Fondo Amarillo fijo + Serpiente Roja recorriendo la tira
 * - Normal Alianza Azul: Fondo Amarillo fijo + Serpiente Azul recorriendo la tira
 * - Entrada de pelota: Flash Rojo rapido
 * - 4 Pelotas listas: Verde puro solido
 * - Disparando: Azul puro solido
 */
@Config
public class GobildaLedSubsystem {

    // Kit 3203-3118-0001 = 2 tiras de 6 LEDs + 2 tiras de 12 LEDs = 36 LEDs en cadena
    public static int NUM_LEDS = 36;
    public static int BRIGHTNESS_PERCENT = 85;

    // IDs oficiales de Animacion (Paginas 10-18 del manual)
    private static final int ANIM_SOLID          = 1;
    private static final int ANIM_BLINK          = 2;
    private static final int ANIM_PULSE          = 3;
    private static final int ANIM_SINE_WAVE      = 4;
    private static final int ANIM_DROID_SCAN     = 5;
    private static final int ANIM_RAINBOW        = 6;
    private static final int ANIM_SNAKES         = 7;
    private static final int ANIM_RAINBOW_SNAKES = 11;

    public enum LedColor {
        OFF(0, 0, 0),
        RED(255, 0, 0),
        ORANGE(255, 55, 0),
        AMBER(255, 110, 0),
        GOLD(255, 145, 0),
        YELLOW(255, 180, 0),     // Amarillo puro brillante (sin saturar a blanco)
        GREEN(0, 255, 0),        // Verde puro (R=0, G=255, B=0)
        AZURE(0, 180, 255),
        BLUE(0, 0, 255),         // Azul puro (R=0, G=0, B=255)
        VIOLET(180, 0, 255),
        WHITE(255, 255, 255);

        public final int r, g, b;

        LedColor(int r, int g, int b) {
            this.r = r;
            this.g = g;
            this.b = b;
        }
    }

    private GoBildaPrismDriver prism = null;
    private int lastConfiguredLeds = -1;
    private String lastStateSignature = "";
    private String connectionDebug = "NO_CONFIGURADO";

    public GobildaLedSubsystem(HardwareMap hardwareMap) {
        try {
            prism = hardwareMap.tryGet(GoBildaPrismDriver.class, "prism");
            if (prism != null) {
                prism.setStripLength(NUM_LEDS, true);
                lastConfiguredLeds = NUM_LEDS;
                connectionDebug = "OK (ID=0x" + Integer.toHexString(prism.getDeviceId()) + ")";
                setRainbow();
            } else {
                connectionDebug = "FALTA_EN_CONFIGURE_ROBOT";
            }
        } catch (Exception e) {
            prism = null;
            connectionDebug = "ERROR_INIT";
        }
    }

    public String getConnectionDebug() {
        return connectionDebug;
    }

    public boolean isConnected() {
        return prism != null;
    }

    private void resetAllLayers() {
        if (prism == null) return;
        // Bit 25 = 1 limpia TODAS las capas (0..9) para evitar mezcla residual de RGB
        prism.setStripLength(NUM_LEDS, true);
    }

    private void setupLayerHeader(int layer, int animType, int brightnessPct) {
        int brightness = Math.max(0, Math.min(100, brightnessPct));
        int endIndex = Math.max(0, Math.min(254, NUM_LEDS - 1));
        // Orden oficial del manual (Pagina 9): 0x00 Tipo -> 0x01 Brillo -> 0x02 Start -> 0x03 Stop
        prism.writeLayerSubReg(layer, 0x00, (byte) animType);
        prism.writeLayerSubReg(layer, 0x01, (byte) brightness);
        prism.writeLayerSubReg(layer, 0x02, (byte) 0);
        prism.writeLayerSubReg(layer, 0x03, (byte) endIndex);
    }

    public void setSolid(LedColor color) {
        if (prism == null) return;
        String sig = "SOLID_" + color.name() + "_" + BRIGHTNESS_PERCENT + "_" + NUM_LEDS;
        if (sig.equals(lastStateSignature)) return;
        lastStateSignature = sig;

        resetAllLayers();
        setupLayerHeader(0, ANIM_SOLID, BRIGHTNESS_PERCENT);
        prism.writeLayerSubReg(0, 0x04, (byte) color.r, (byte) color.g, (byte) color.b);
    }

    public void setRainbow() {
        if (prism == null) return;
        String sig = "RAINBOW_" + BRIGHTNESS_PERCENT + "_" + NUM_LEDS;
        if (sig.equals(lastStateSignature)) return;
        lastStateSignature = sig;

        resetAllLayers();
        setupLayerHeader(0, ANIM_RAINBOW, BRIGHTNESS_PERCENT);
        prism.writeLayerFloat(0, 0x04, 0.0f);
        prism.writeLayerFloat(0, 0x05, 360.0f);
        prism.writeLayerFloat(0, 0x06, 0.55f);
        prism.writeLayerSubReg(0, 0x07, (byte) 0);
        prism.writeLayerSubReg(0, 0x09, (byte) 24);
    }

    public void setBlink(LedColor color) {
        if (prism == null) return;
        String sig = "BLINK_" + color.name() + "_" + BRIGHTNESS_PERCENT + "_" + NUM_LEDS;
        if (sig.equals(lastStateSignature)) return;
        lastStateSignature = sig;

        resetAllLayers();
        setupLayerHeader(0, ANIM_BLINK, BRIGHTNESS_PERCENT);
        prism.writeLayerSubReg(0, 0x04, (byte) color.r, (byte) color.g, (byte) color.b);
        prism.writeLayerSubReg(0, 0x05, (byte) 0, (byte) 0, (byte) 0); // Apagado entre destellos
        prism.writeLayerInt32(0, 0x06, 180); // Periodo rapido 180 ms
        prism.writeLayerInt32(0, 0x07, 90);  // 90 ms encendido
    }

    /**
     * Modo Normal por Alianza (Pagina 2 y Pagina 14 del manual):
     * - Layer 0: Amarillo fijo en toda la tira.
     * - Layer 1: Serpiente del color de la alianza (ROJO o AZUL) con fondo transparente (0x000000).
     */
    public void setYellowWithAllianceChase(LedColor chaseColor) {
        if (prism == null) return;
        String sig = "YELLOW_CHASE_" + chaseColor.name() + "_" + BRIGHTNESS_PERCENT + "_" + NUM_LEDS;
        if (sig.equals(lastStateSignature)) return;
        lastStateSignature = sig;

        resetAllLayers();

        // Capa 0: Base Amarilla fija (un poco mas tenue para que resalte la luz de alianza)
        int baseBrightness = Math.max(20, (int) (BRIGHTNESS_PERCENT * 0.65));
        setupLayerHeader(0, ANIM_SOLID, baseBrightness);
        prism.writeLayerSubReg(0, 0x04,
                (byte) LedColor.YELLOW.r,
                (byte) LedColor.YELLOW.g,
                (byte) LedColor.YELLOW.b
        );

        // Capa 1: Luz de alianza pasando por toda la tira amarilla (Snakes sobre fondo transparente)
        setupLayerHeader(1, ANIM_SNAKES, BRIGHTNESS_PERCENT);
        prism.writeLayerSubReg(1, 0x04, (byte) 1); // 1 solo color de serpiente
        prism.writeLayerSubReg(1, 0x05,
                (byte) chaseColor.r,
                (byte) chaseColor.g,
                (byte) chaseColor.b
        );
        prism.writeLayerFloat(1, 0x06, 0.60f);     // Velocidad fluida
        prism.writeLayerSubReg(1, 0x07, (byte) 0); // Forward
        prism.writeLayerSubReg(1, 0x08, (byte) 0); // Sin espacio extra entre serpientes
        prism.writeLayerSubReg(1, 0x09, (byte) 18);// Repeticion limpia a lo largo de los 36 LEDs
        prism.writeLayerSubReg(1, 0x0A, (byte) 0, (byte) 0, (byte) 0); // 0x000000 = Transparente (deja ver el amarillo de Layer 0)
        prism.writeLayerSubReg(1, 0x0B, (byte) 6); // Largo de la luz que pasa (6 LEDs)
    }

    public void update() {
        if (prism == null) return;
        if (NUM_LEDS != lastConfiguredLeds) {
            prism.setStripLength(NUM_LEDS, false);
            lastConfiguredLeds = NUM_LEDS;
        }
    }

    public void stop() {
        if (prism != null) {
            lastStateSignature = "";
            setSolid(LedColor.OFF);
            prism = null;
        }
    }
}