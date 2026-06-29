import matplotlib.pyplot as plt
import numpy as np
import pandas as pd
import os

plt.style.use('seaborn-v0_8-poster') 




def DFT(x):
    """
    Function to calculate the 
    discrete Fourier Transform 
    of a 1D real-valued signal x
    """

    N = len(x)
    n = np.arange(N)
    k = n.reshape((N, 1))
    e = np.exp(-2j * np.pi * k * n / N)
    
    X = np.dot(e, x)
    
    return X


def get_column_slice_as_numpy(file_path, header, start_row, end_row):
    """
    Reads a CSV or Excel file and returns a specific column as a numpy array of floats,
    sliced to only include the data between start_row and end_row.
    """
    # 1. Determine if it's a CSV or Excel file
    ext = os.path.splitext(file_path)[1].lower()
    
    try:
        if ext == '.csv':
            df = pd.read_csv(file_path)
        elif ext in ['.xls', '.xlsx']:
            df = pd.read_excel(file_path)
        else:
            raise ValueError(f"Unsupported file format '{ext}'. Use .csv or .xlsx")
        
        # 2. Check if the header actually exists
        if header not in df.columns:
            raise ValueError(f"Header '{header}' not found. Available headers: {list(df.columns)}")
            
        # 3. Extract column, SLICE the rows, force to float, and convert to numpy
        # Note: .iloc handles standard 0-indexed slicing
        numpy_array = df[header].iloc[start_row:end_row].astype(float).to_numpy()
        
        return numpy_array
        
    except Exception as e:
        print(f"Error processing file: {e}")
        return None

# ==========================================
# Example usage:
# Get the first 1000 data points (rows 0 through 999 of the data)
# data_chunk = get_column_slice_as_numpy("LOG_000.csv", "GyroX", 0, 1000)
# print(data_chunk)
# ==========================================


# Set the signal x

# sampling rate in Hz
sr = 2000


# sampling interval
N = 512 # number of samples
first_row = 85487
x = get_column_slice_as_numpy(r"E:\LOG_005.xlsx", "AccX", first_row, (first_row + N))
#13368
#85487
#391168


"""
ts = 1.0/sr
t = np.arange(0,1,ts)
freq = 700.
x = 3*np.sin(2*np.pi*freq*t)

print(x)

freq = 4
x += np.sin(2*np.pi*freq*t)

freq = 7   
x += 0.5* np.sin(2*np.pi*freq*t)

plt.figure(figsize = (8, 6))
plt.plot(t, x, 'r')
plt.ylabel('Amplitude')

plt.show()"""



# Run the DFT function on the signal x

X = DFT(x)

# calculate the frequency

n = np.arange(N)
T = N/sr
freq = n/T

# Shows only the frequencies below the Nyquist frequency

n_oneside = N//2
k_min = 0
k_max = 100

# get the one side frequency
f_oneside = freq[k_min:k_max]

# normalize the amplitude
X_oneside =X[k_min:k_max]/n_oneside


plt.figure(figsize = (12, 6))
plt.stem(f_oneside, abs(X_oneside), 'b', \
         markerfmt=" ", basefmt="-b")
plt.xlabel('Freq (Hz)')
plt.ylabel('DFT Amplitude |X(freq)|')
plt.show()