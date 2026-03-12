# Install & Configuration 

### Important Dependancies:
- python3
- git
- pip
- pyenv
- pyenv-virtualenv
- mercurial
- arm-none-eabi-{gcc,gdb,binutils,newlib}

## Step-by-step

- Install all dependancies via your package manager (we'll be assuming an Arch Linux environment).

- Add the lines below into your `.bashrc` and `.bash_profile` 
```
export PYENV_ROOT="$HOME/.pyenv"
[[ -d $PYENV_ROOT/bin ]] && export
PATH="$PYENV_ROOT/bin:$PATH"
eval "$(pyenv init - bash)"
eval "$(pyenv virtualenv-init - bash)"
```

- After you get all the dependencies set up, clone this repository and go into the directory. 

- Install python version `3.11.9` (or lower) using the command `pyenv install 3.11.9` 

- Create a virtual environment with the command `pyenv virtualenv mbed-env` which'll use the python version we installed with pyenv (assuming you haven't other versions installed).  

- Activate the new python virtual environment w/ cmd `pyenv activate mbed-env`

- Set-up the repo dir to be managed by the aforemade env by the cmd `pyenv local mbed-env`

- Test that this is working by typing `python --version`. You should see `3.11.9` or whatever version you installed.

- Install mbed-cli via `python -m pip install mbed-cli`

- Test that it is working by typing `mbed`

- Create a new mbed project using mbed-cli via the cmd `mbed new .`

- Check that your mbed-os version is correct by running `mbed ls` 

- Set compilation target of project with the cmd `mbed target NUCLEO_F401RE`

- Set toolchain using cmd `mbed toolchain GCC_ARM`

- Compile the libraries with `mbed compile` (this'll take a minute)

- Install the Battery Monitor Library `mbed add http://os.mbed.com/users/EmbeddedSam/code/Nucleo_F401RE_DS271_Battery_Monitor/`

- Remove the main file in the library directory (as we're using this as just a library)

- Import LCD Library (http://os.mbed.com/users/askksa12543/code/C12832/)

- You're now ready to start programming!

## References: 
- [Official MBed CLI1 Set Up Guide](https://os.mbed.com/docs/mbed-os/v6.16/build-tools/install-and-set-up.html)
- Arduous trial and error mostly




# 🚀 How to Set Up and Run This Project in VS Code (Local Environment)

Welcome to the **Group 11** repository! If you are pulling this code for the first time, you might see a bunch of red error lines in VS Code. 

> 💡 **Don't panic! The code is completely fine.** > Because the Mbed OS library is huge (over 3000 files), we purposely ignored it in our `.gitignore` to keep the repository lightweight and clean. The errors are simply because your local VS Code cannot find these underlying hardware files yet.

Please follow this step-by-step guide to configure your local VS Code environment correctly.

---

## 🛠️ Prerequisites

Before you start, make sure you have the following installed on your PC:
* **[Visual Studio Code](https://code.visualstudio.com/)** with the **C/C++ extension** installed.
* **[Mbed CLI](https://os.mbed.com/docs/mbed-os/v6.15/build-tools/install-and-set-up.html)** (Command Line Interface).
* **GNU Arm Embedded Toolchain** (e.g., GCC 9 2020-q2-update).

---

## 📂 Step 1: Clone the Repository

Open your terminal (or VS Code integrated terminal) and clone the repository to your local machine:

```bash
git clone <YOUR_GITHUB_REPO_URL>
cd <YOUR_REPO_FOLDER_NAME>
```

---

## 📦 Step 2: Download the Missing Mbed OS (Crucial!)

Since the `mbed-os` folder is not on GitHub, you need to download the actual library files based on our configuration (Mbed OS 6.17.0). Run the following command in the terminal at the root of the project:

```bash
mbed deploy
```

> ⏳ **Note:** Wait a few minutes. This command will read the `.lib` files and download the complete Mbed OS source code directly into your folder.

---

## 🔧 Step 3: Fix VS Code "Fake" Errors (IntelliSense Setup)

Even after downloading the library, VS Code might still show "undeclared identifier" errors because it doesn't know we are programming for an ARM microcontroller. Let's fix the IntelliSense engine:

### 3.1 Generate the Configuration
Run this command to automatically generate a VS Code configuration folder for our specific board:

```bash
mbed export -i vscode_gcc_arm -m NUCLEO_F401RE
```

### 3.2 Tweak the Configuration File
1. In the VS Code explorer, open the newly generated `.vscode/c_cpp_properties.json` file.
2. Find the `"compilerPath"` line. Ensure it points to your actual ARM GCC executable path. 
   * *Example (Windows):* `"compilerPath": "C:\\Program Files (x86)\\GNU Arm Embedded Toolchain\\9 2020-q2-update\\bin\\arm-none-eabi-g++.exe"` **(Don't forget the `.exe` at the end!)**
3. Find `"intelliSenseMode"` and change it to:
   * `"intelliSenseMode": "windows-gcc-arm"` *(or `"gcc-arm"` for Mac/Linux)*
4. **Save** the file.

### 3.3 Force VS Code to Wake Up
Sometimes VS Code disables its error-checking engine accidentally. Let's force it back on:
1. Press `Ctrl + ,` (Windows/Linux) or `Cmd + ,` (Mac) to open VS Code Settings.
2. Search for **`intelliSenseEngine`**. Ensure `C_Cpp: Intelli Sense Engine` is set to **`default`** (NOT `Tag Parser`).
3. Search for **`errorSquiggles`**. Ensure `C_Cpp: Error Squiggles` is set to **`enabled`** (NOT `enabledIfIncludesResolve`).
4. Press `Ctrl + Shift + P`, type **`Reload Window`**, and hit Enter.

> 🎉 **Give the database icon at the bottom right a minute to spin.** Once it finishes, all those fake red lines should disappear!

---

## ⚙️ Step 4: Compile the Code

To build the project and generate the executable `.bin` file, run:

```bash
mbed compile -m NUCLEO_F401RE -t GCC_ARM
```

If the compilation is successful, it will print **`Success!`** and show you the path to the generated `.bin` file (usually located inside `BUILD/NUCLEO_F401RE/GCC_ARM/`).

---

## ⚡ Step 5: Flash the Microcontroller

1. **Plug in:** Connect your STM32 Nucleo-F401RE board to your computer via USB. It will mount as a USB flash drive (usually named `NODE_F401RE`).
2. **Flash:** Drag and drop the generated `.bin` file directly into this drive.
3. **Run:** The communication LED on the board will flash rapidly. Once it stops, press the black **RESET** button on the board.

**Your code is now running! 🚗💨**
