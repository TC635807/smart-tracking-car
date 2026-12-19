"""K210 快速自检脚本：在内存中运行 30 帧摄像头采集 + LCD 显示后自动退出（不修改 /flash/main.py）。"""
import gc
import lcd
import sensor
import utime


def main():
    lcd.init()
    sensor.reset()
    sensor.set_pixformat(sensor.RGB565)
    sensor.set_framesize(sensor.QVGA)
    sensor.skip_frames(time=500)

    clock = utime.clock()
    print("[K210] Camera OK: %dx%d, mem_free=%d" % (sensor.width(), sensor.height(), gc.mem_free()))

    for i in range(30):
        clock.tick()
        img = sensor.snapshot()
        img.draw_cross(img.width() // 2, img.height() // 2, color=(0, 255, 0), size=10, thickness=2)
        img.draw_string(4, 4, "FPS: %.1f" % clock.fps(), color=(255, 255, 0), scale=2)
        lcd.display(img)
        if (i + 1) % 10 == 0:
            print("[K210] Frame %d/30, FPS=%.1f" % (i + 1, clock.fps()))

    print("[K210] Self-test PASSED!")


if __name__ == "__main__":
    main()
