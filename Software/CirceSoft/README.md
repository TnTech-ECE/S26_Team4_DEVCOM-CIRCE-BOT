Download all files onto a laptop. 

Start terminal in ground folder to run CirceSoft.

•	Set up

o	Power on the Raspberry Pi 5 (RPi) and laptop 

o	Connect the laptop and Raspberry Pi 5 using a CAT5e ethernet cable and an ethernet adapter if need be

o	Temporarily connect the Raspberry Pi 5 to a mouse, keyboard, and monitor

o	Download Ubuntu on Raspberry Pi 5 if needed 

•	Initialize 

o	Connect the Raspberry Pi 5 and the laptop to the internet and download the files needed to run the programs on both

o	Navigate to the folder with the program on the Raspberry Pi 5 and laptop and open a terminal on each

o	Download the required objects on RPi

	sudo apt install python3-pip

	python3 -m venv venv && source venv/bin/activate

	pip install “websockets>=13” protobuf

o	If objects need to be updated run this code instead

	sudo apt update

	sudo apt install python3-websockets

o	Ensure python3 and the required objects are downloaded on the laptop in the CirceSoft folder

o	Using the terminal, locate the IP address on the Raspberry Pi 5 and laptop

	For the RPi run hostname -I to find the IP address

	For the laptop navigate to settings to find IP address

o	Use ping on both RPi and Laptop to ensure ethernet is connected

o	In the event that the laptop is not able to ping the RPi try the following:

	Set a temporary IP address for the Pi 

•	sudo ip addr add <IP address> dev eth0

•	sudo ip link set eth0 up

•	ip addr show eth0

	Check your firewall and check what connections have access to your laptop

	Enable communication to/from port 8000 on laptop firewall

o	Ensure all the files needed are in their respective folders on the RPi and laptop

	The RPi and laptop need both proto files to run 

	To test the connection, the actual robot data is needed using ROS to properly test the connection (part of the navigation and O.S. subsystems)

	A script with fake data under the same variable names may be used as an alternative method of communication for the RPi 

•	Test connection

o	Once the ping is tested and the required objects are downloaded run the given code

	For the RPi run: python circebot_comm.py

	For the laptop terminal run: python circesoft_comm.py 

o	WebSocket’s/TCP connection should establish, and the proto files should be sent

