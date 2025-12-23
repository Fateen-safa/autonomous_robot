from multiprocessing.shared_memory import SharedMemory
import time

# Create a shared memory block with a custom name
custom_name = "my_shared_memory"
shared_mem = SharedMemory(create=True, size=128, name=custom_name)

# Write some data to the shared memory
data = b"Hello from Process 1!"
shared_mem.buf[:len(data)] = data

print(f"Shared memory '{custom_name}' created and data written.")
print("Waiting... Press Ctrl+C to exit.")

# Keep the process alive to demonstrate
try:
    while True:
        time.sleep(1)
except KeyboardInterrupt:
    print("Cleaning up shared memory...")
    shared_mem.close()
    shared_mem.unlink()
