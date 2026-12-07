# TMCL-IDE Change-Log

### Version 4.14.0 released
[1]: https://www.analog.com/en/resources/evaluation-hardware-and-software/software/software-download.html?swpart=SD_KYC4128
[2]: https://www.analog.com/en/resources/evaluation-hardware-and-software/software/software-download.html?swpart=SD_XD2OTWG

Download the latest TMCL-IDE installer from **Software Download | Analog Devices**: [Windows][1] or [Linux][2].      

---

- **TMC6460 Wizard**
>+ Adding better support to configure velocity and position loop down sampling factors. 

>+ Adding better support to configure velocity meter.

>+ Current loop tuning:
>>* UI updates. The user can now design the step response based on as simulation and can then compare simulated with actual results. 
>>* Adding choice to manually input datasheet R&L values if automatic identification fails. 
>>* For automatic identification, adding protection to abort measurement when supply voltage drops during the measurement. 

>+ Velocity loop tuning updated: 
>>* Autotuning is now the default.
>>* Updated velocity loop system id algorithm. The latest version should work significantly more reliable with low resolution encoders such as hall.
>>* Fixing an issue with performing system id in constraint applications.

>+ Multiple minor bug fixes.

- **Add TMC3241 EVAL**

- **TMC9660 | TMC5262 TMC2262**
>+ Bug fixes.

<!--  <i>
### Version 4.13.0 released

- **TMC6460 Wizard**
>   Added new automatic velocity and position loop autotuning to the Wizard.

>   Added automatic ABN count detection to the Wizard page for ABN encoders.

>   Fixed an issue in the feedback configuration.

>   Fixed tuning page behavior in case of abort. 

>   Updated guide texts.

- **TMC6460 Flags Overview**
>   Design reworked.

- **TMC6460 Scaling Settings**
>   Now offers an offline mode that can be used to calculate scaling values.

### Version 4.12.0 released

- TMC9660
>   Bugfix in the Velocity/Position autotuning

>   UBLToolsIntegrator now uses version 1.2.0 and supports addons

- TMC6460
>   Register scope tool updated selection

>   Flags tool update

>   Minor bugfixes

>   Support for secondary encoders in the TMC6460 Wizard

- TMC8100: new RAM tool

### Version 4.11.0 released

- Add <b>TMC6460-EVAL</b> tools
- Improvement of TMC9660 and TMC8100 tools
- Fixed path to CANopen tools

### Version 4.10.0 released

- Fixed instabilities when loading some EVAL-Boards

### Version 4.9.1 released

- Fixed instabilities when loading some EVAL-Boards
- Improvement of tab handling in the Register-Browser

### Version 4.9.0 released
[1]: https://www.analog.com/en/resources/evaluation-hardware-and-software/software/software-download.html?swpart=SD_DI3KF0U
[2]: https://www.analog.com/en/resources/evaluation-hardware-and-software/software/software-download.html?swpart=SD_E8QJBZX

Download the latest TMCL-IDE installer from **Software Download | Analog Devices**: [Windows][1] or [Linux][2].      

- Add TMC5241 and TMC2241 Eval

### Version 4.8.0 released
[1]: https://www.analog.com/en/resources/evaluation-hardware-and-software/software/software-download.html?swpart=SD_0GC9QOH
[2]: https://www.analog.com/en/resources/evaluation-hardware-and-software/software/software-download.html?swpart=SD_HBRJGDT

- Add TMC5262 and TMC2262 Eval
- TMC9660: Wizard - add DC Motor Support
- TMC4671: PI Tuning, Biquad - rework
- Direct Mode: Add Binary, Hex view
- General: Switch to Qt 5.15.19-64Bit framework

-->
