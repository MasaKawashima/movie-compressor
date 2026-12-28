partdown 3
assembly "ロボット用IMUケース" {
  use base = part("base.part")
  use sensor_board = part("sensor_board.part")
  use header = part("header.part")
  use spacers = part("spacer.part", copies: 4)
  use main_board = part("main_board.part")
  use usb = part("usb.part")
  use swd = part("swd.part")
  use xh_can = part("xh.part")
  use xh_uart = part("xh.part")
  use lid = part("lid.part")
  use screws_top = part("screw.part", length: 16 mm, copies: 4)
  use screws_bottom = part("screw.part", length: 10 mm, copies: 4)

  // 基板と部品はケースと同じ座標で描いてある
  joint j_sensor = fixed(base.origin, sensor_board.origin, same_way: true)
  joint j_header = fixed(base.origin, header.origin, same_way: true)
  joint j_main = fixed(base.origin, main_board.origin, same_way: true)
  joint j_usb = fixed(base.origin, usb.origin, same_way: true)
  joint j_swd = fixed(base.origin, swd.origin, same_way: true)
  joint j_spacers = fixed(base.spacer_seats, spacers.foot, same_way: true)
  joint j_can = fixed(base.can, xh_can.seat, same_way: true)
  joint j_uart = fixed(base.uart, xh_uart.seat, same_way: true)
  joint j_lid = fixed(base.origin, lid.origin, same_way: true)
  joint j_top = fixed(lid.screw_seats, screws_top.head, same_way: true)
  joint j_bottom = fixed(base.screw_seats, screws_bottom.head, same_way: true)
  fit threads_top = threaded(screws_top, spacers)
  fit threads_bottom = threaded(screws_bottom, spacers)

  check no_collisions(sweep: [])
}
