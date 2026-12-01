using System;
using System.Net;
using System.Net.Http.Json;
using System.Text.Json;
using System.Threading.Tasks;
using bloom.Models;
using bloom.Tests.TestHelpers;
using Microsoft.AspNetCore.Identity;
using Microsoft.AspNetCore.Mvc.Testing;
using Microsoft.Extensions.DependencyInjection;
using Xunit;

namespace bloom.Tests.Integration;

public class SassyMTests(BloomWebApplicationFactory factory) : IClassFixture<BloomWebApplicationFactory>
{
    [Fact]
    public async Task AdminProvisionsOfficeAndStudentMessageStaysInItsInbox()
    {
        const string root = "/api/sassy-m";
        using var anonymous = factory.CreateClient(new WebApplicationFactoryClientOptions { AllowAutoRedirect = false });
        var email = $"sassy-{Guid.NewGuid():N}@example.com";
        var account = new { name = "Office assistant", email, password = TestDataSeeder.DefaultPassword };

        Assert.Equal(HttpStatusCode.Unauthorized, (await anonymous.PostAsJsonAsync(root + "/accounts", account)).StatusCode);
        using var scope = factory.Services.CreateScope();
        var users = scope.ServiceProvider.GetRequiredService<UserManager<Account>>();
        var admin = await TestDataSeeder.CreateAccountAsync(users, "Admin");
        Assert.True((await users.AddToRoleAsync(admin, "Admin")).Succeeded);
        using var adminClient = await AuthTestHelper.CreateAuthorizedClientAsync(factory, admin);
        var created = await adminClient.PostAsJsonAsync(root + "/accounts", account);
        created.EnsureSuccessStatusCode();
        var officeId = (await created.Content.ReadFromJsonAsync<JsonElement>()).GetProperty("kioskId").GetGuid();

        using var assistant = factory.CreateClient(new WebApplicationFactoryClientOptions { AllowAutoRedirect = false });
        var login = await assistant.PostAsJsonAsync("/api/user/login", new { account.email, account.password });
        login.EnsureSuccessStatusCode();
        Assert.Equal("SassyM", (await login.Content.ReadFromJsonAsync<JsonElement>())
            .GetProperty("user").GetProperty("role").GetString());
        Assert.Equal(HttpStatusCode.Forbidden, (await assistant.GetAsync(root + "/dashboard")).StatusCode);
        Assert.Equal(HttpStatusCode.Forbidden, (await assistant.GetAsync("/api/user/me")).StatusCode);
        const string replacementPassword = "Personal-Sassy1!";
        var changed = await assistant.PostAsJsonAsync(root + "/accounts/password",
            new { currentPassword = account.password, newPassword = replacementPassword });
        changed.EnsureSuccessStatusCode();
        using var fresh = factory.CreateClient();
        Assert.Equal(HttpStatusCode.BadRequest, (await fresh.PostAsJsonAsync("/api/user/login",
            new { account.email, account.password })).StatusCode);
        var personalLogin = await fresh.PostAsJsonAsync("/api/user/login",
            new { account.email, password = replacementPassword });
        personalLogin.EnsureSuccessStatusCode();
        Assert.False((await personalLogin.Content.ReadFromJsonAsync<JsonElement>())
            .GetProperty("user").GetProperty("mustChangePassword").GetBoolean());
        Assert.Equal(HttpStatusCode.Forbidden, (await fresh.GetAsync("/api/user/me")).StatusCode);
        Assert.Equal(HttpStatusCode.Forbidden, (await assistant.PostAsJsonAsync(root + "/accounts", account)).StatusCode);
        Assert.Equal(HttpStatusCode.Unauthorized, (await anonymous.GetAsync(root + "/dashboard")).StatusCode);
        Assert.Equal(HttpStatusCode.Forbidden, (await adminClient.GetAsync(root + "/dashboard")).StatusCode);
        Assert.Equal(HttpStatusCode.NoContent, (await assistant.PutAsJsonAsync(root + "/settings",
            new { sass = 90, hours = "Thursday at 2 p.m." })).StatusCode);

        var kiosk = $"{root}/kiosk/{Guid.NewGuid()}";
        Assert.Equal(HttpStatusCode.Unauthorized, (await anonymous.PostAsync(kiosk, null)).StatusCode);
        Assert.Equal(HttpStatusCode.Forbidden, (await assistant.PostAsync(kiosk, null)).StatusCode);
        Assert.Equal(HttpStatusCode.Unauthorized, (await anonymous.PostAsync(kiosk + "/microphone", null)).StatusCode);
        Assert.Equal(HttpStatusCode.Forbidden, (await assistant.PostAsync(kiosk + "/microphone", null)).StatusCode);
        Assert.Equal(HttpStatusCode.Unauthorized, (await anonymous.PostAsJsonAsync(
            $"/api/rsr-study/animation-playback/robots/{Guid.NewGuid()}/microphone", new { state = "listening" })).StatusCode);

        var invalidLink = $"{root}/hands-free/{Guid.NewGuid()}/ask";
        Assert.Equal(HttpStatusCode.NotFound,
            (await anonymous.PostAsJsonAsync(invalidLink, new { text = "When are office hours?" })).StatusCode);

        var office = $"{root}/office/{officeId}";
        var answer = await anonymous.PostAsJsonAsync(office + "/ask", new { text = "When are office hours?" });
        answer.EnsureSuccessStatusCode();
        Assert.Contains("Thursday at 2 p.m.", (await answer.Content.ReadFromJsonAsync<JsonElement>())
            .GetProperty("answer").GetString());
        var missing = await anonymous.PostAsJsonAsync(office + "/ask", new { text = "What is the office location?" });
        missing.EnsureSuccessStatusCode();
        var missingAnswer = (await missing.Content.ReadFromJsonAsync<JsonElement>()).GetProperty("answer").GetString();
        Assert.Contains("office location", missingAnswer);
        Assert.DoesNotContain("I don’t have a verified answer", missingAnswer);
        var greeting = await anonymous.PostAsJsonAsync(office + "/ask", new { text = "Who are you?" });
        greeting.EnsureSuccessStatusCode();
        Assert.Contains("I have a personality", (await greeting.Content.ReadFromJsonAsync<JsonElement>())
            .GetProperty("answer").GetString());
        var message = await anonymous.PostAsJsonAsync(office + "/messages", new { text = "Can we meet next week?" });
        Assert.Equal(HttpStatusCode.NoContent, message.StatusCode);
        var dashboard = await assistant.GetFromJsonAsync<JsonElement>(root + "/dashboard");
        Assert.Equal("Can we meet next week?", dashboard.GetProperty("messages")[0].GetProperty("text").GetString());
    }
}
