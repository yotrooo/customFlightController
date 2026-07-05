import serial
import time

# close teensy serial port when using bluetooth

# COM9, 115200 baud rate. Timeout set higher just in case of Bluetooth lag.
ser = serial.Serial("COM9", 115200, timeout=2)

def retrieveData():
    # Wait until data is actually sitting in the receiving buffer
    start_time = time.time()
    while ser.in_waiting == 0:
        # If it takes more than 3 seconds, break the loop to prevent freezing
        if time.time() - start_time > 3:
            return "Error: No response from Teensy (Timeout)"
        time.sleep(0.01) # Tiny sleep to prevent Python from maxing out your CPU
        
    # Once data is waiting, read it and decode
    data = ser.readline().decode('ascii')
    return data.strip()

def sendData(string):
    ser.write((string + "\n").encode('ascii'))
    ser.flush() # CRITICAL: Forces the OS to send the data over Bluetooth immediately

print("--- Teensy Bluetooth Terminal ---")
print("Enter var_name to print.")
print("Enter var_name=value to set. (remember to change it later in code, all changes will be deleted upon reboot)")

while True:
    uInput = input("Enter To Send Data: ")
    
    # Only send if the user actually typed something
    if uInput.strip() != "":
        sendData(uInput)
        print("Teensy Response: " + retrieveData())
        print("-" * 30) # Prints a divider line for readability


