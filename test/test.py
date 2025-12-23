from multiprocessing.shared_memory import SharedMemory

# Use the shared memory name printed by Process 1
shared_mem_name = input("Enter the shared memory name: ")

# Attach to the existing shared memory block
shared_mem = SharedMemory(name=shared_mem_name)

# Read data from the shared memory
data = bytes(shared_mem.buf[:128]).rstrip(b'\x00')
print(f"Data read from shared memory: {data.decode()}")

# Cleanup
shared_mem.close()


