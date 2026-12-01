using System.Net;
using System.Reflection;
using System.Text;
using bloom.Models;
using bloom.Services;
using bloom.Data;
using bloom.Repositories;
using Microsoft.AspNetCore.Authentication.Cookies;
using Microsoft.AspNetCore.Identity;
using Microsoft.EntityFrameworkCore;
using Microsoft.AspNetCore.OpenApi;
using Microsoft.Extensions.Options;
using Pomelo.EntityFrameworkCore.MySql.Internal;
using Microsoft.AspNetCore.DataProtection;
using System.Security.Cryptography.X509Certificates;
using Microsoft.AspNetCore.Authentication.JwtBearer;
using Microsoft.IdentityModel.Tokens;

// Load .env (if present) into process environment variables for local development.
// Must run before WebApplication.CreateBuilder, which snapshots env vars into IConfiguration.
// Existing environment variables always win, so this never overrides real deployment config.
var envFilePath = Path.Combine(Directory.GetCurrentDirectory(), ".env");
if (File.Exists(envFilePath))
{
    foreach (var line in File.ReadAllLines(envFilePath))
    {
        var trimmed = line.Trim();
        if (trimmed.Length == 0 || trimmed.StartsWith('#'))
            continue;

        var separatorIndex = trimmed.IndexOf('=');
        if (separatorIndex <= 0)
            continue;

        var key = trimmed[..separatorIndex].Trim();
        var value = trimmed[(separatorIndex + 1)..].Trim().Trim('"');

        if (Environment.GetEnvironmentVariable(key) is null)
            Environment.SetEnvironmentVariable(key, value);
    }
}

var builder = WebApplication.CreateBuilder(args);

// Get ConnectionString
var build_environmment = builder.Environment.EnvironmentName;
var ConnectionString = build_environmment == "Production"
        ? builder.Configuration.GetConnectionString("ProductionConnection")
        : builder.Configuration.GetConnectionString("DefaultConnection");
var ArSrConnectionString = build_environmment == "Production"
        ? builder.Configuration.GetConnectionString("ProdArsrConnection")
        : builder.Configuration.GetConnectionString("DevArsrConnection");

var redactedConnectionString = System.Text.RegularExpressions.Regex.Replace(
    ConnectionString ?? "", @"(?i)(password|pwd)=[^;]*", "$1=***");
Console.WriteLine($"ConnectionString: {redactedConnectionString}");

//  ============ Add services to the container. ============


if (build_environmment == "Development")
{
    builder.Services.AddOpenApi();
    builder.Services.AddEndpointsApiExplorer();
    builder.Services.AddSwaggerGen(options =>
    {
        var xmlFilename = $"{Assembly.GetExecutingAssembly().GetName().Name}.xml";
        options.IncludeXmlComments(Path.Combine(AppContext.BaseDirectory, xmlFilename));
    });
    // builder.WebHost.ConfigureKestrel(options =>
    // {
    //     options.ListenAnyIP(8080);   // HTTP
    //     options.ListenAnyIP(2443, listenOptions => listenOptions.UseHttps()); // HTTPS optional
    // });

    // Unencrypted (no cert needed in dev), but still persisted to the dpkeys volume so
    // container restarts/rebuilds don't invalidate every logged-in cookie. Without this,
    // keys default to the container's ephemeral filesystem and every restart forces a
    // silent re-login (localStorage still says "logged in", every [Authorize] call 401s).
    var devKeyringPath = builder.Configuration["DataProtection:KeyringPath"] ?? "/var/dpkeys";
    builder.Services.AddDataProtection()
        .PersistKeysToFileSystem(new DirectoryInfo(devKeyringPath))
        .SetApplicationName("BloomServer");
}
else
{
    var certPath = builder.Configuration["DataProtection:CertPath"]
        ?? "/etc/bloom/certs/bloomserver.pfx";
    var certPassword = builder.Configuration["DataProtection:CertPassword"]
        ?? throw new InvalidOperationException(
            "DataProtection:CertPassword is not configured. Set the DataProtection__CertPassword environment variable.");
    var keyringPath = builder.Configuration["DataProtection:KeyringPath"]
        ?? "/var/dpkeys";

    var cert = X509CertificateLoader.LoadPkcs12FromFile(certPath, certPassword);

    builder.Services.AddDataProtection()
        .PersistKeysToFileSystem(new DirectoryInfo(keyringPath))
        .SetApplicationName("BloomServer")
        .SetDefaultKeyLifetime(TimeSpan.FromDays(90))
        .ProtectKeysWithCertificate(cert);
}

// Add DB Context
builder.Services.AddDbContext<BloomDbContext>(options =>
    options.UseMySql(ConnectionString,
        new MySqlServerVersion(new Version(11, 7, 2)),
        mySqlOptions => mySqlOptions.EnableRetryOnFailure(
                maxRetryCount: 5,
                maxRetryDelay: TimeSpan.FromSeconds(30),
                errorNumbersToAdd: null

    )));


// arsr db context
builder.Services.AddDbContext<ArSrDbContext>(options =>
    options.UseMySql(ArSrConnectionString,
        new MySqlServerVersion(new Version(11, 7, 2)),
        mySqlOptions => mySqlOptions.EnableRetryOnFailure(
                maxRetryCount: 5,
                maxRetryDelay: TimeSpan.FromSeconds(30),
                errorNumbersToAdd: null
    )));

// ArSr services
builder.Services.AddScoped<IArSrService, ArSrService>();
builder.Services.AddScoped<ArSrTranscriptionService>();
builder.Services.AddHttpClient("ArSrMicroservice", client =>
{
    client.BaseAddress = new Uri(builder.Configuration["ArSr:MicroserviceUrl"]
        ?? "http://arsr-service:5050");
    client.Timeout = TimeSpan.FromMinutes(5); // WhisperX can take time on long sessions
});


// Add identity
builder.Services.AddIdentity<Account, IdentityRole>(options =>
{
    options.Password.RequireDigit = true;
    options.Password.RequiredLength = 6;
    options.Password.RequireNonAlphanumeric = false;
})
.AddEntityFrameworkStores<BloomDbContext>()
.AddDefaultTokenProviders();

// Identity's application cookie: return 401/403 for API calls instead of redirecting to a login page.
// Also relax cookie security so LAN dev (cross-origin, plain HTTP) can carry the cookie.
//
// SameSite=None + SecurePolicy.Always looks like it should allow this, but does the
// opposite: None requires Secure, and browsers only transmit a Secure cookie over
// plain HTTP on origins they treat as "potentially trustworthy" -- localhost/127.0.0.1
// only, NOT a LAN IP like http://192.168.x.x. So the cookie silently never comes back
// on any machine other than the one running Docker, and every [Authorize] endpoint
// 401s (e.g. GET /api/user/clients, POST session join for robot pairing).
// Frontend and backend here are always same host/different port (same-site, just
// cross-origin), so SameSite=Lax is sufficient -- it only restricts cross-site
// requests, not same-site ones. SecurePolicy.SameAsRequest makes the cookie Secure
// when served over HTTPS (prod) and plain when served over HTTP (LAN dev), so it
// actually gets sent back in both cases.
builder.Services.ConfigureApplicationCookie(options =>
{
    options.Cookie.Name = "bloom_cookie";
    options.Cookie.HttpOnly = true;
    options.Cookie.SameSite = SameSiteMode.Lax;
    options.Cookie.SecurePolicy = CookieSecurePolicy.SameAsRequest;

    options.Events.OnRedirectToLogin = ctx =>
    {
        if (ctx.Request.Path.StartsWithSegments("/api"))
        {
            ctx.Response.StatusCode = StatusCodes.Status401Unauthorized;
            return Task.CompletedTask;
        }
        ctx.Response.Redirect(ctx.RedirectUri);
        return Task.CompletedTask;
    };
    options.Events.OnRedirectToAccessDenied = ctx =>
    {
        if (ctx.Request.Path.StartsWithSegments("/api"))
        {
            ctx.Response.StatusCode = StatusCodes.Status403Forbidden;
            return Task.CompletedTask;
        }
        ctx.Response.Redirect(ctx.RedirectUri);
        return Task.CompletedTask;
    };
});

// AddAuthentication() without a default scheme preserves Identity's cookie as the default.
// JWT is available via the "JwtOnly" / "JwtOrCookie" policies below.
builder.Services.AddAuthentication()
    .AddJwtBearer(options =>
    {
        options.TokenValidationParameters = new TokenValidationParameters
        {
            ValidateIssuer = false,
            ValidateAudience = false,
            ValidateLifetime = true,
            ValidateIssuerSigningKey = true,
            IssuerSigningKey = new SymmetricSecurityKey(Encoding.UTF8.GetBytes(
                builder.Configuration["Jwt:Key"]
                    ?? throw new InvalidOperationException("Jwt:Key is not configured.")
            ))
        };
    });

// =========== Add Custom Services ===========
builder.Services.AddScoped<IAccountService, AccountService>();
builder.Services.AddScoped<IRobotService, RobotService>();
builder.Services.AddScoped<IRobotProfileService, RobotProfileService>();
builder.Services.AddScoped<ILessonService, LessonService>();
builder.Services.AddScoped<ILessonProgressService, LessonProgressService>();
builder.Services.AddScoped<IAssignmentService, AssignmentService>();

// Lesson AI assistant — calls Azure OpenAI for lesson/step generation
builder.Services.AddScoped<ILessonAiService, LessonAiService>();
builder.Services.AddHttpClient("AzureOpenAILesson", client =>
{
    var endpoint = builder.Configuration["AZURE_OPENAI_ENDPOINT"]
        ?? throw new InvalidOperationException("AZURE_OPENAI_ENDPOINT is not configured.");
    client.BaseAddress = new Uri(endpoint);
    client.DefaultRequestHeaders.Add("api-key", builder.Configuration["AZURE_OPENAI_KEY"]
        ?? throw new InvalidOperationException("AZURE_OPENAI_KEY is not configured."));
    client.Timeout = TimeSpan.FromSeconds(60);
});

// Add RobotSession Services and Repositories
builder.Services.AddSingleton<IRobotStateRepository, InMemoryRobotStateRepository>();
builder.Services.AddScoped<IRobotSessionRepository, RobotSessionRepository>();
builder.Services.AddScoped<ISessionCodeService, SessionCodeService>();
builder.Services.AddScoped<IRobotSessionService, RobotSessionService>();
builder.Services.AddScoped<IRobotStateService, RobotStateService>();
builder.Services.AddScoped<ISLPClientService, SLPClientService>();
builder.Services.AddSingleton<IStepControlService, StepControlService>();
builder.Services.AddSingleton<IRepeatRequestDetector, RepeatRequestDetector>();
builder.Services.AddSingleton<IIdleModeService, IdleModeService>();
builder.Services.AddSingleton<IVoiceOverrideService, VoiceOverrideService>();
builder.Services.AddSingleton<IRsrSpeechService, RsrSpeechService>();
builder.Services.AddSingleton<RsrAnimationPlayback>();
builder.Services.AddScoped<SassyMAccountProvisioner>();
builder.Services.AddMemoryCache();

// AutoRSR microservice integration
var autoRsrBaseUrl = builder.Configuration["AutoRsr:BaseUrl"] ?? "http://localhost:5050";
builder.Services.AddHttpClient("StudyBox", client => client.Timeout = TimeSpan.FromMinutes(15));
builder.Services.AddSingleton<bloom.Services.StudyBoxUploader>();

builder.Services.AddHttpClient("AutoRsr", client =>
{
    client.BaseAddress = new Uri(autoRsrBaseUrl);
    client.Timeout = TimeSpan.FromMinutes(10);
});
builder.Services.AddScoped<IRsrService, RsrService>();

// Add MVC model
builder.Services.AddControllersWithViews();

builder.Services.AddSession(options =>
{
    options.IdleTimeout = TimeSpan.FromMinutes(30);
    options.Cookie.HttpOnly = true;
    options.Cookie.IsEssential = true;
    options.Cookie.SameSite = SameSiteMode.Lax;  // or None+Secure if you really need cross-site
});

// Enable CORS for development
// TODO: add production check
builder.Services.AddCors(options => {
    options.AddDefaultPolicy(policy => {
        policy
            .SetIsOriginAllowed(origin => {
                var uri = new Uri(origin);
                // allow localhost + RFC1918 LAN ranges in dev
                return uri.Host == "localhost"
                    || uri.Host.StartsWith("127.")
                    || uri.Host.StartsWith("192.168.")
                    || uri.Host.StartsWith("10.")
                    || (uri.Host.StartsWith("172.") && int.TryParse(uri.Host.Split('.')[1], out var o) && o >= 16 && o <= 31);
            })
            .AllowAnyHeader()
            .AllowAnyMethod()
            .AllowCredentials();
    });
});


builder.Services.AddAuthorization(options =>
{
    options.AddPolicy("JwtOnly", policy => policy
        .AddAuthenticationSchemes(JwtBearerDefaults.AuthenticationScheme)
        .RequireAuthenticatedUser());

    options.AddPolicy("CookieOnly", policy => policy
        .AddAuthenticationSchemes(IdentityConstants.ApplicationScheme)
        .RequireAuthenticatedUser());

    options.AddPolicy("JwtOrCookie", policy => policy
        .AddAuthenticationSchemes(JwtBearerDefaults.AuthenticationScheme, IdentityConstants.ApplicationScheme)
        .RequireAuthenticatedUser());
});

var app = builder.Build();

// ============ Configure the HTTP request pipeline. ============
if (app.Environment.IsDevelopment())
{
    // The default HSTS value is 30 days. You may want to change this for production scenarios, see https://aka.ms/aspnetcore-hsts.
    app.MapOpenApi();
    app.UseSwagger();
    app.UseSwaggerUI();
}
else
{
    app.UseHsts();
}

// app.UseHttpsRedirection();
app.UseCors();
app.UseDefaultFiles();
app.UseStaticFiles();

app.UseRouting();
app.UseSession();
app.UseAuthentication();
// Temporary credentials can establish a session only to complete password setup.
app.Use(async (context, next) =>
{
    var path = context.Request.Path.Value ?? "";
    var passwordSetup = path.Equals("/api/rsr-study/auth/password", StringComparison.OrdinalIgnoreCase) ||
        path.Equals("/api/rsr-study/auth/session", StringComparison.OrdinalIgnoreCase) ||
        path.Equals("/api/rsr-study/auth/logout", StringComparison.OrdinalIgnoreCase);
    if (context.User.Identity?.IsAuthenticated == true &&
        context.User.HasClaim(c => c.Type == StudyAccountProvisioner.PasswordChangeClaim) &&
        path.StartsWith("/api/", StringComparison.OrdinalIgnoreCase) && !passwordSetup)
    {
        context.Response.StatusCode = 403;
        await context.Response.WriteAsJsonAsync(new { message = "Set your personal password before accessing the study.", mustChangePassword = true });
        return;
    }
    await next();
});
// Sassy M accounts can use their own routes and the existing pairing endpoints.
app.Use(async (context, next) =>
{
    var path = context.Request.Path.Value ?? "";
    if (!context.User.IsInRole(SassyMAccountProvisioner.Role) || !path.StartsWith("/api/", StringComparison.OrdinalIgnoreCase))
    {
        await next();
        return;
    }

    var parts = path.TrimEnd('/').ToLowerInvariant().Split('/', StringSplitOptions.RemoveEmptyEntries);
    var login = path.Equals("/api/user/login", StringComparison.OrdinalIgnoreCase);
    var logout = path.Equals("/api/rsr-study/auth/logout", StringComparison.OrdinalIgnoreCase);
    var setup = path.Equals("/api/sassy-m/accounts/password", StringComparison.OrdinalIgnoreCase);
    var pending = context.User.HasClaim(claim => claim.Type == SassyMAccountProvisioner.PasswordChangeClaim);
    var method = context.Request.Method;
    var pairing = parts is ["api", "session", "join", _] && HttpMethods.IsGet(method)
        || parts is ["api", "session", _, "robots"] && HttpMethods.IsGet(method)
        || parts is ["api", "session", _, "user"] && HttpMethods.IsDelete(method);
    var speech = parts is ["api", "rsr-speech", "sentences"] && HttpMethods.IsGet(method)
        || parts is ["api", "rsr-speech", _, "queue"] && HttpMethods.IsPost(method);
    var dashboard = context.Request.Path.StartsWithSegments("/api/sassy-m", StringComparison.OrdinalIgnoreCase);
    if (login || logout || setup || (!pending && (dashboard || pairing || speech)))
    {
        await next();
        return;
    }

    context.Response.StatusCode = StatusCodes.Status403Forbidden;
    await context.Response.WriteAsJsonAsync(new
    {
        message = pending ? "Set your personal password before opening Sassy M." : "This account is limited to Sassy M.",
        mustChangePassword = pending
    });
});
app.UseAuthorization();



using (var scope = app.Services.CreateScope())
{
    var db = scope.ServiceProvider.GetRequiredService<BloomDbContext>();

    // WebApplicationFactory-based integration tests (tests/Integration/BloomWebApplicationFactory.cs)
    // swap this DbContext to an in-memory SQLite connection. The checked-in EF Core migrations
    // were generated against MySQL/Pomelo and contain MySQL-specific SQL, so Migrate() throws
    // under SQLite. EnsureCreated() builds the schema directly from the current model instead
    // (no migration history involved) -- provider-agnostic and sufficient for tests. Real
    // deployments (MySQL) are unaffected: this branch is purely additive to the test path.
    if (db.Database.ProviderName == "Microsoft.EntityFrameworkCore.Sqlite")
        db.Database.EnsureCreated();
    else
        db.Database.Migrate();

    var roleManager = scope.ServiceProvider.GetRequiredService<RoleManager<IdentityRole>>();
    await BloomDbContext.SeedDatabaseRoles(roleManager);

    var userManager = scope.ServiceProvider.GetRequiredService<UserManager<Account>>();
    // One-shot provisioning uses Identity validation and never starts the web listener.
    if (builder.Configuration.GetValue<bool>("ProvisionStudyAccount"))
    {
        await StudyAccountProvisioner.CreateAsync(userManager,
            Environment.GetEnvironmentVariable("STUDY_ACCOUNT_LOGIN") ?? "",
            Environment.GetEnvironmentVariable("STUDY_ACCOUNT_PASSWORD") ?? "",
            Environment.GetEnvironmentVariable("STUDY_ACCOUNT_ROLE") ?? "Researcher");
        Console.WriteLine("Study account created.");
        return;
    }
    if (builder.Configuration.GetValue<bool>("ProvisionSassyMAccount"))
    {
        var email = Environment.GetEnvironmentVariable("SASSY_M_ACCOUNT_EMAIL") ?? "";
        var passwordFile = Environment.GetEnvironmentVariable("SASSY_M_ACCOUNT_PASSWORD_FILE");
        if (string.IsNullOrWhiteSpace(email) || string.IsNullOrWhiteSpace(passwordFile))
            throw new InvalidOperationException("Provide a Sassy M email and password file.");
        var password = (await File.ReadAllTextAsync(passwordFile)).TrimEnd('\r', '\n');
        var accounts = scope.ServiceProvider.GetRequiredService<SassyMAccountProvisioner>();
        var (result, _) = await accounts.CreateAsync("Sassy M", email, password);
        if (!result.Succeeded)
            throw new InvalidOperationException(string.Join(" ", result.Errors.Select(error => error.Description)));
        Console.WriteLine("Sassy M account created. Password change required at sign-in.");
        return;
    }
    // Check if admin account exists, if not create one
    await BloomDbContext.SeedDatabaseAdminUser(userManager);

    await LessonSeeder.SeedLessonsFromFilesAsync(db, userManager);
}

app.MapControllers();

app.MapFallbackToFile("index.html");

app.Run();


public partial class Program
{
    
}