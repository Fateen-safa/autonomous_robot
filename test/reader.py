from multiprocessing.shared_memory import SharedMemory

# Attach to the shared memory block using the custom name
custom_name = "my_shared_memory"
shared_mem = SharedMemory(name=custom_name)

# Read data from the shared memory
data = bytes(shared_mem.buf[:128]).rstrip(b'\x00')
print(f"Data read from shared memory '{custom_name}': {data.decode()}")

# Cleanup
shared_mem.close()
shared_mem.unlink()
