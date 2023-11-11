import os

def rename_files(starting_directory):
    for root, dirs, files in os.walk(starting_directory):
        for file in files:
            if file == 'run_batch.py':
                old_path = os.path.join(root, file)
                new_path = os.path.join(root, 'run_batch.py')
                os.rename(old_path, new_path)
                print(f'Renamed: {old_path} to {new_path}')

# Replace 'your_directory_path' with the actual path of the directory where you want to start the renaming process.
rename_files('/home/piotr/dev/MRPP/MRPP-Py/')
