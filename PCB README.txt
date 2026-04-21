dont know how to use it? ASK AI.
(if AI also doesn’t know… good luck 👍)

anyway, I used EasyEDA to draw both the schematic and layout.

A friendly reminder on how you can possibly improve MY DESIGN (please do):

USE a chip to handle UART.
We used 4 UARTs directly from paired GPIO on the RPi…
it works, but it’s not pretty, not scalable, and definitely not what I would do again.
Do yourself a favour — use a proper UART bridge chip (e.g. MAX14830).

Upgrade the H-bridge.
The one I used is… ancient.
(Dr Lai had it lying around during prototyping, and I just rolled with it.
(by the way he also suggested there should be built-in h-bridge in the motor. NO it doesn't)
You should switch to a modern MOSFET-based H-bridge like TB6612 or anything better.

email me if you have any question: lei.ling.kai@gmail.com