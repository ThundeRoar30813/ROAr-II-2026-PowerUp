package org.firstinspires.ftc.teamcode.Subsystems;

import com.qualcomm.robotcore.hardware.I2cAddr;
import com.qualcomm.robotcore.hardware.I2cDeviceSynchDevice;
import com.qualcomm.robotcore.hardware.I2cDeviceSynchSimple;
import com.qualcomm.robotcore.hardware.I2cWaitControl;
import com.qualcomm.robotcore.hardware.configuration.annotations.DeviceProperties;
import com.qualcomm.robotcore.hardware.configuration.annotations.I2cDeviceType;

import java.nio.ByteBuffer;
import java.nio.ByteOrder;

/**
 * Driver oficial para goBILDA Prism RGB LED Driver (SKU: 3118-2855-0001).
 * Al tener @I2cDeviceType, aparece directamente en "Configure Robot" en la Driver Station.
 */
@I2cDeviceType
@DeviceProperties(
        name = "goBILDA Prism RGB Driver",
        xmlTag = "GoBildaPrismDriver",
        description = "goBILDA Prism RGB LED Driver (I2C 0x38)"
)
public class GoBildaPrismDriver extends I2cDeviceSynchDevice<I2cDeviceSynchSimple> {

    public static final I2cAddr DEFAULT_I2C_ADDR = I2cAddr.create7bit(0x38);

    public static final int REG_DEVICE_ID = 0x00;
    public static final int REG_STATUS    = 0x05;
    public static final int REG_CONTROL   = 0x06;
    public static final int REG_ARTBOARD  = 0x07;
    public static final int REG_LAYER_0   = 0x08;

    public GoBildaPrismDriver(I2cDeviceSynchSimple deviceClient, boolean deviceClientIsOwned) {
        super(deviceClient, deviceClientIsOwned);
        this.deviceClient.setI2cAddress(DEFAULT_I2C_ADDR);
        super.registerArmingStateCallback(false);
    }

    @Override
    protected synchronized boolean doInitialize() {
        deviceClient.setI2cAddress(DEFAULT_I2C_ADDR);
        return true;
    }

    @Override
    public Manufacturer getManufacturer() {
        return Manufacturer.Other;
    }

    @Override
    public String getDeviceName() {
        return "goBILDA Prism RGB Driver";
    }

    public int getDeviceId() {
        byte[] b = deviceClient.read(REG_DEVICE_ID, 1);
        return (b != null && b.length > 0) ? (b[0] & 0xFF) : -1;
    }

    /**
     * Configura la longitud de la cadena LED y limpia animaciones previas (Registro 0x06).
     */
    public void setStripLength(int numLeds, boolean clearAnimations) {
        int count = Math.max(1, Math.min(255, numLeds));
        int controlWord = (60 & 0x7FFF)
                | (1 << 15)
                | ((count & 0xFF) << 16)
                | (1 << 24)
                | (clearAnimations ? (1 << 25) : 0);

        ByteBuffer buf = ByteBuffer.allocate(4).order(ByteOrder.LITTLE_ENDIAN);
        buf.putInt(controlWord);
        deviceClient.write(REG_CONTROL, buf.array(), I2cWaitControl.WRITTEN);
    }

    /**
     * Escribe un sub-registro en la capa indicada (0..9 -> registros 0x08..0x11).
     */
    public void writeLayerSubReg(int layer, int subReg, byte... data) {
        int layerReg = REG_LAYER_0 + Math.max(0, Math.min(9, layer));
        byte[] packet = new byte[1 + data.length];
        packet[0] = (byte) (subReg & 0xFF);
        System.arraycopy(data, 0, packet, 1, data.length);
        deviceClient.write(layerReg, packet, I2cWaitControl.WRITTEN);
    }

    public void writeLayerFloat(int layer, int subReg, float value) {
        ByteBuffer buf = ByteBuffer.allocate(4).order(ByteOrder.LITTLE_ENDIAN);
        buf.putFloat(value);
        writeLayerSubReg(layer, subReg, buf.array());
    }

    public void writeLayerInt32(int layer, int subReg, int value) {
        ByteBuffer buf = ByteBuffer.allocate(4).order(ByteOrder.LITTLE_ENDIAN);
        buf.putInt(value);
        writeLayerSubReg(layer, subReg, buf.array());
    }
}