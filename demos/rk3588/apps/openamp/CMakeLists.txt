set(SRC main.c rpmsg_backend.c rpmsg_service.c
    demo_uart.c
    demo_timer.c
    demo_gpio.c
    demo_wdt.c
)

add_library(openamp OBJECT ${SRC})
