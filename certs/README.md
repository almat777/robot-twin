# certs

Нужна только если на ПК стоит фильтр HTTPS (корпоративный прокси или антивирус, например
ESET SSL Filter) и сборка образа падает с ошибкой `CERTIFICATE_VERIFY_FAILED`.

Положите сюда корневой сертификат фильтра в файл `corp-ca.pem` (формат PEM). Сборка добавит его
к обычному набору сертификатов, проверка HTTPS остаётся включённой. Файлы `*.pem` в Git не попадают.

Выгрузить сертификат ESET из хранилища Windows (PowerShell):

```powershell
$c = Get-ChildItem Cert:\LocalMachine\Root | Where-Object Subject -match 'ESET SSL Filter CA' | Select-Object -First 1; "-----BEGIN CERTIFICATE-----`n$([Convert]::ToBase64String($c.RawData,'InsertLineBreaks'))`n-----END CERTIFICATE-----" | Set-Content certs\corp-ca.pem -Encoding ascii
```
