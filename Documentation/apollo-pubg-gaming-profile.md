# شبکهٔ بازی در Apollo (Mi 10T Pro)

این یادداشت تنظیمات شبکهٔ موجود در `apollo_defconfig` را برای PUBG توضیح می‌دهد. شبکهٔ کرنل نمی‌تواند پینگ سرور بازی یا کیفیت رادیویی را تضمین کند؛ بازی‌های آنلاین معمولاً از UDP استفاده می‌کنند، بنابراین تغییر الگوریتم TCP congestion control به‌تنهایی تأخیر ورودی/بازی را کم نمی‌کند.

## آنچه از قبل در apollo_defconfig فعال است

- `CONFIG_TCP_CONG_BBR=y` و `CONFIG_TCP_CONG_BBR2=y`، با `CONFIG_DEFAULT_TCP_CONG="bbr2"`: BBR2 الگوریتم پیش‌فرض TCP در زمان ساخت است. این انتخاب فقط روی اتصال‌های TCP اثر دارد و لزوماً پروتکل ترافیک PUBG را تغییر نمی‌دهد.
- `CONFIG_NET_SCH_FQ_CODEL=y`، `CONFIG_NET_SCH_DEFAULT=y` و `CONFIG_DEFAULT_FQ_CODEL=y`: پشتیبانی و مقدار پیش‌فرض fq_codel در کرنل فعال است. این Kconfig تضمین نمی‌کند که Android/MIUI در زمان اجرا برای هر رابط شبکه همین qdisc را انتخاب کند؛ سیاست vendor و ابزارهای userspace ممکن است آن را تعیین یا جایگزین کنند.
- Wi-Fi و Bluetooth با درایورهای پلتفرم موجود فعال‌اند. این تغییرات درایور، firmware، توان رادیویی یا محدودیت حرارتی را دستکاری نمی‌کنند.

این‌ها در تنظیمات پایهٔ `apollo_defconfig` از قبل وجود دارند؛ برای همین هیچ الگوریتم TCP یا qdisc تازه‌ای به‌صورت اجباری اضافه نشده است. اعمال کورکورانهٔ مقادیر sysctl، خاموش‌کردن power saving با دستورات عمومی، یا جایگزینی qdisc بدون مشاهدهٔ پیکربندی واقعی رابط می‌تواند اثر معکوس داشته باشد یا با سیاست‌های MIUI تداخل کند.

## توصیه‌های کم‌خطر برای تست

1. در صورت پشتیبانی روتر و سیگنال خوب، به شبکهٔ Wi-Fi پنج گیگاهرتز متصل شو؛ در غیر این صورت اتصال پایدارتر را انتخاب کن.
2. گوشی را نزدیک روتر نگه‌دار و هنگام بازی از دانلود/آپلود سنگین روی همان شبکه جلوگیری کن.
3. یک‌بار با Wi-Fi و یک‌بار با دیتای موبایل پینگ و نوسان را در خود بازی مقایسه کن؛ نتیجه به ISP، مسیر سرور و ازدحام شبکه وابسته است.
4. کنترلر DualSense از Bluetooth استفاده می‌کند؛ تأخیر کنترلر و تأخیر شبکه دو مسیر جدا هستند. شلوغی باند ۲٫۴ گیگاهرتز می‌تواند تداخل ایجاد کند، پس در صورت امکان Wi-Fi پنج گیگاهرتز را امتحان کن.
5. محدودیت‌های حرارتی یا تنظیمات امنیتی شبکه را برای کاهش پینگ غیرفعال نکن.

## منابع

- Linux kernel networking documentation: https://www.kernel.org/doc/html/latest/networking/
- Linux kernel FQ-CoDel documentation: https://www.kernel.org/doc/html/latest/scheduler/sched-fair.html (FQ-CoDel is a networking qdisc; runtime qdisc selection is managed separately by the networking stack/userspace.)
- Android connectivity documentation: https://source.android.com/docs/core/connect
- Linux kernel BBR source/documentation: https://github.com/google/bbr

این مخزن با این تغییر مستندات، تنظیمات شبکهٔ `apollo_defconfig` را عوض نمی‌کند؛ هیچ تضمینی برای کاهش پینگ یا تأخیر پابجی وجود ندارد و تفاوت باید روی دستگاه و شبکهٔ واقعی سنجیده شود.
