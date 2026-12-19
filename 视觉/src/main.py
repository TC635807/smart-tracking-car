"""K210 视觉模块基础测试：摄像头采集 + LCD 实时显示 + 帧率输出"""
import lcd
import sensor
import utime


def main():
    lcd.init()

    sensor.reset()
    sensor.set_pixformat(sensor.RGB565)
    sensor.set_framesize(sensor.QVGA)  # 320x240
    sensor.skip_frames(time=1000)

    clock = utime.clock()
    last_log = utime.ticks_ms()
    print("[K210] Camera & LCD started!")

    while True:
        clock.tick()
        img = sensor.snapshot()

        # 在画面中心绘制十字准星（便于调试小车摄像头对准）
        cx = img.width() // 2
        cy = img.height() // 2
        img.draw_cross(cx, cy, color=(0, 255, 0), size=10, thickness=2)

        fps = clock.fps()
        img.draw_string(4, 4, "FPS: %.1f" % fps, color=(255, 255, 0), scale=2)
        lcd.display(img)

        now = utime.ticks_ms()
        if utime.ticks_diff(now, last_log) >= 1000:
            print("[K210] FPS=%.1f" % fps)
            last_log = now


if __name__ == "__main__":
    main()
