Hi from the guy doing software, 

If you plan to use Ubuntu Server, glhf, because it's gonna be a pain when it comes to connecting to the network and so on. Best is to use Ubuntu OS (Please use LTS)

Please see references and have a good understanding before reading the code (testfailcase.py), as it will save you a lot of time. Also, be mentally prepared to translate the hex that the device gives you. (Took me a while to figure out what's going on.) So, make sure you brush up on the hex conversion.

A few things that the future team could help with:

1. Color matrix, unable to figure out the command to actually make it work.
2. Large Motor (This one has been tested on both Ubuntu and RPi OS), for some reason, is unable to get the data from both scenarios.

Only once you are done reading testfailcase.py, proceed to understand the rest.

If anything, testfailcase.py should not be touched at all because it is the final safety barrier.

References: 
https://bjr2016.neocities.org/UartProtocol 
https://bjr2016.neocities.org/UartDriver 
https://github.com/pybricks/technical-info/blob/master/uart-protocol.md 

Worst comes to worst, AI, Codex is your best friend, as mentioned in the PCB README.

If anything, please email me at:henryfhq@gmail.com for queries on testfailcase.py and anything software-related, such as setup, Linux commands to check, and so on.

