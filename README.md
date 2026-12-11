# Mise en œuvre du capteur BMP280

## Adresses I²C possibles
* **Adresses 7 bits :**
  * **`0x76`** (`0b1110110`) lorsque la broche **SDO** est reliée à **GND**.
  * **`0x77`** (`0b1110111`) lorsque la broche **SDO** est reliée à **$V_{DDIO}$**.
* **Note STM32 HAL :** L'API HAL attend une adresse sur 8 bits (décalée d'un bit vers la gauche pour laisser la place au bit R/W), soit **`0xEC`** (`0x76 << 1`) ou **`0xEE`** (`0x77 << 1`).

## Identification du composant
* **Registre :** **`0xD0`** (`id` — champ `chip_id[7:0]`, lecture seule).
* **Valeur attendue :** **`0x58`**.

## Configuration en mode normal
* **Registre :** **`0xF4`** (`ctrl_meas`).
* **Bits de mode :** **`mode[1:0]`** (bits 1 et 0) doivent être fixés à **`11`** en binaire (`0x03`).
* **Configuration complète demandée pour le TP :**
  * `osrs_t[2:0]` (bits 7:5) = `010` (Temperature oversampling $\times 2$)
  * `osrs_p[2:0]` (bits 4:2) = `101` (Pressure oversampling $\times 16$)
  * `mode[1:0]` (bits 1:0) = `11` (Normal mode)
  * **Valeur complète à écrire dans `0xF4` :** `0b01010111` = **`0x57`**.

---

## Registres d'étalonnage (Calibration / Trimming)
* **Plage d'adresses :** **`0x88` à `0xA1`** (26 registres de 8 bits en lecture seule, `calib00` à `calib25`, organisés en paires LSB/MSB pour former des mots de 16 bits) :

![Compensation parameter storage](Compensation_parameter_storage.png)

## Registres de température 
* **Registres :** **`0xFA` à `0xFC`** :
  * **`0xFA`** (`temp_msb`) : bits `[19:12]` (`ut[19:12]`)
  * **`0xFB`** (`temp_lsb`) : bits `[11:4]` (`ut[11:4]`)
  * **`0xFC`** (`temp_xlsb`, bits 7:4) : bits `[3:0]` (`ut[3:0]`), les bits `[3:0]` du registre sont à `0`.
* **Format :** Entier **non signé sur 20 bits** (`ut[19:0]`), reconstitué par :
  ```c
  int32_t adc_T = ((int32_t)temp_msb << 12) | ((int32_t)temp_lsb << 4) | ((int32_t)temp_xlsb >> 4);
  ```

## Registres de pression
* **Registres :** **`0xF7` à `0xF9`** (lecture en rafale / *burst read* recommandée) :
  * **`0xF7`** (`press_msb`) : bits `[19:12]` (`up[19:12]`)
  * **`0xF8`** (`press_lsb`) : bits `[11:4]` (`up[11:4]`)
  * **`0xF9`** (`press_xlsb`, bits 7:4) : bits `[3:0]` (`up[3:0]`), les bits `[3:0]` du registre sont à `0`.
* **Format :** Entier **non signé sur 20 bits** (`up[19:0]`), reconstitué par :
  ```c
  int32_t adc_P = ((int32_t)press_msb << 12) | ((int32_t)press_lsb << 4) | ((int32_t)press_xlsb >> 4);
  ```

## Fonctions de compensation en entier 32 bits
* **Fonctions C :**
  * `bmp280_compensate_T_int32(BMP280_S32_t adc_T)` : calcule la température en centièmes de °C (résolution $0,01\text{ }^\circ\text{C}$) et met à jour la variable globale `t_fine` nécessaire au calcul de la pression.
  * `bmp280_compensate_P_int32(BMP280_S32_t adc_P)` : calcule la pression compensée en Pascals (`uint32_t`).

```c

// Returns temperature in DegC, resolution is 0.01 DegC. Output value of "5123" equals 51.23 DegC.
// t_fine carries fine temperature as global value
BMP280_S32_t t_fine;

BMP280_S32_t bmp280_compensate_T_int32(BMP280_S32_t adc_T)
{
    BMP280_S32_t var1, var2, T;
    var1 = ((((adc_T >> 3) - ((BMP280_S32_t)dig_T1 << 1))) * ((BMP280_S32_t)dig_T2)) >> 11;
    var2 = (((((adc_T >> 4) - ((BMP280_S32_t)dig_T1)) * ((adc_T >> 4) - ((BMP280_S32_t)dig_T1))) >> 12) *
            ((BMP280_S32_t)dig_T3)) >> 14;
    t_fine = var1 + var2;
    T = (t_fine * 5 + 128) >> 8;
    return T;
}

// Returns pressure in Pa as unsigned 32 bit integer. Output value of "96386" equals 96386 Pa = 963.86 hPa
BMP280_U32_t bmp280_compensate_P_int32(BMP280_S32_t adc_P)
{
    BMP280_S32_t var1, var2;
    BMP280_U32_t p;
    var1 = (((BMP280_S32_t)t_fine) >> 1) - (BMP280_S32_t)64000;
    var2 = (((var1 >> 2) * (var1 >> 2)) >> 11) * ((BMP280_S32_t)dig_P6);
    var2 = var2 + ((var1 * ((BMP280_S32_t)dig_P5)) << 1);
    var2 = (var2 >> 2) + (((BMP280_S32_t)dig_P4) << 16);
    var1 = (((dig_P3 * (((var1 >> 2) * (var1 >> 2)) >> 13)) >> 3) + ((((BMP280_S32_t)dig_P2) * var1) >> 1)) >> 18;
    var1 = ((((32768 + var1)) * ((BMP280_S32_t)dig_P1)) >> 15);
    if (var1 == 0)
    {
        return 0; // avoid exception caused by division by zero
    }
    p = (((BMP280_U32_t)(((BMP280_S32_t)1048576) - adc_P) - (var2 >> 12))) * 3125;
    if (p < 0x80000000)
    {
        p = (p << 1) / ((BMP280_U32_t)var1);
    }
    else
    {
        p = (p / (BMP280_U32_t)var1) * 2;
    }
    var1 = (((BMP280_S32_t)dig_P9) * ((BMP280_S32_t)(((p >> 3) * (p >> 3)) >> 13))) >> 12;
    var2 = (((BMP280_S32_t)(p >> 2)) * ((BMP280_S32_t)dig_P8)) >> 13;
    p = (BMP280_U32_t)((BMP280_S32_t)p + ((var1 + var2 + dig_P7) >> 4));
    return p;
}
```